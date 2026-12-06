from __future__ import annotations

import tomllib
from pathlib import Path

import pytest

from yuanmeng_mcp.catalog.loader import CatalogRepository


def test_catalog_integrity_passes_pin_pad_and_mandatory_net_checks() -> None:
    repo = CatalogRepository.load_default()
    issues = repo.validate_integrity()
    assert issues == []


def test_five_mandatory_blocks_exist_and_carry_review_provenance() -> None:
    repo = CatalogRepository.load_default()
    mandatory = [
        "power_input_2s_usb_iso",
        "buck_servo_dual_5v",
        "buck_logic_3v3",
        "mcu_esp32s3_wroom_core",
        "servo_pca9685_8ch_split",
    ]
    for block_id in mandatory:
        blk = repo.get_block(block_id)
        assert blk.mandatory is True
        assert blk.verification_status in {"vendor_ref_pending_ee_review", "ee_verified"}
        assert blk.source_reference
        assert blk.datasheet_url
        assert blk.datasheet_page
        assert blk.datasheet_verified is True


def test_servo_buck_sized_for_worst_case_mg92b_stall() -> None:
    repo = CatalogRepository.load_default()
    mg92b = repo.get_actuator("mg92b")
    blk = repo.get_block("buck_servo_dual_5v")
    assert blk.electrical_ratings["ocp_min_a"] > 4 * (mg92b.stall_ma_by_v["5.0"] / 1000.0)


def test_pca9685_block_has_oe_pullup_resistor_to_3v3() -> None:
    repo = CatalogRepository.load_default()
    blk = repo.get_block("servo_pca9685_8ch_split")
    oe_nets = [n for n in blk.internal_nets if any(p.endswith(".OE") for p in n.pins)]
    assert len(oe_nets) == 1
    assert any(p.startswith("R_OE_PU.") for p in oe_nets[0].pins)
    # R_OE_PU must pull up to +3V3 and OE_CTRL must be exposed as external port
    v33_nets = [n for n in blk.internal_nets if any(p.startswith("R_OE_PU.") for p in n.pins) and n is not oe_nets[0]]
    assert len(v33_nets) == 1
    assert any(port.port_name == "OE_CTRL" and port.pin_ref.endswith(".OE") for port in blk.external_ports)


def test_pyproject_forbids_agpl_and_easyeda2kicad() -> None:
    data = tomllib.loads(Path("pyproject.toml").read_text(encoding="utf-8"))
    deps = [d.lower() for d in data["project"]["dependencies"]]
    dev_deps = [d.lower() for d in data.get("dependency-groups", {}).get("dev", [])]
    opt_deps = [
        d.lower()
        for group in data["project"].get("optional-dependencies", {}).values()
        for d in group
    ]
    all_deps = [*deps, *dev_deps, *opt_deps]
    assert not any("easyeda2kicad" in d for d in all_deps)


def test_validate_integrity_catches_pin_pad_mismatch_and_dangling_pin() -> None:
    repo = CatalogRepository.load_default()

    # 1. Broken component pin count != footprint_pad_count
    broken_comp = repo.get_component("ti_tps562201ddcr").model_copy(
        update={"footprint_pad_count": 99}
    )
    bad_repo_pad = repo.with_overrides(components={"ti_tps562201ddcr": broken_comp})
    pad_issues = bad_repo_pad.validate_integrity()
    assert any("footprint_pad_count" in msg and "ti_tps562201ddcr" in msg for msg in pad_issues)

    # 2. Dangling mandatory pin inside a subcircuit block
    buck_3v3 = repo.get_block("buck_logic_3v3")
    trimmed_nets = [
        n.model_copy(update={"pins": [p for p in n.pins if p != "U_BUCK_3V3.EN"]})
        for n in buck_3v3.internal_nets
    ]
    bad_blk = buck_3v3.model_copy(update={"internal_nets": trimmed_nets})
    bad_repo_pin = repo.with_overrides(blocks={"buck_logic_3v3": bad_blk})
    pin_issues = bad_repo_pin.validate_integrity()
    assert any("buck_logic_3v3" in msg and "U_BUCK_3V3" in msg and "EN" in msg for msg in pin_issues)

    # 3. Golden default pointing to a restricted MCU pin
    mcu = repo.get_mcu_pin_table()
    bad_mcu = mcu.model_copy(
        update={
            "golden_defaults": {
                **mcu.golden_defaults,
                "servo_pca9685_8ch_split.OE_CTRL": "GPIO35",
            }
        }
    )
    bad_repo_mcu = repo.with_overrides(mcu_pin_tables={mcu.mcu_id: bad_mcu})
    mcu_issues = bad_repo_mcu.validate_integrity()
    assert any("GPIO35" in msg and "forbidden_flash_psram" in msg for msg in mcu_issues)

    # 4. Verify core IC pad counts explicitly
    assert repo.get_component("esp32_s3_wroom_1_n16r8").footprint_pad_count == 41
    assert repo.get_component("nxp_pca9685pw").footprint_pad_count == 28
    assert repo.get_component("ti_tps56628dda").footprint_pad_count == 9
    assert repo.get_component("ti_tps562201ddcr").footprint_pad_count == 6


def test_catalog_query_and_mcu_restrictions() -> None:
    repo = CatalogRepository.load_default()

    templates = repo.query("template")
    assert any(item["id"] == "quadruped_8dof_pet" for item in templates)

    servos = repo.query("actuator", "mg92b")
    assert [s["id"] for s in servos] == ["mg92b"]

    bats = repo.query("battery", "xt30")
    assert any(b["id"] == "lipo_2s_800mah_20c_xt30" for b in bats)

    blocks = repo.query("block", "buck")
    assert {b["block_id"] for b in blocks} == {"buck_servo_dual_5v", "buck_logic_3v3"}

    mcu = repo.get_mcu_pin_table()
    assert len(mcu.pins) == 36
    by_gpio = {rule.gpio: rule for rule in mcu.pins}
    for g in ("GPIO35", "GPIO36", "GPIO37"):
        assert by_gpio[g].restriction == "forbidden_flash_psram"
    for g in ("GPIO0", "GPIO3", "GPIO45", "GPIO46"):
        assert by_gpio[g].restriction == "strapping_forbidden"
    for g in ("GPIO19", "GPIO20"):
        assert by_gpio[g].restriction == "usb_native_reserved"
    for g in ("GPIO43", "GPIO44"):
        assert by_gpio[g].restriction == "uart0_debug_reserved"

    vbat_gpio = mcu.golden_defaults["power_input_2s_usb_iso.VBAT_ADC"]
    assert by_gpio[vbat_gpio].adc_unit == "ADC1"
    assert by_gpio[vbat_gpio].restriction == "none"

    with pytest.raises(KeyError):
        repo.get_actuator("unknown_servo")
