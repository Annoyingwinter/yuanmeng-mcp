"""Tests for declarative CircuitComposer, deterministic ERC, and artifact exporters."""

from __future__ import annotations

import csv
import json
import shutil
import subprocess
from pathlib import Path

import pytest

from yuanmeng_mcp.catalog.loader import CatalogRepository
from yuanmeng_mcp.models.catalog import BlockExternalPort, BlockInternalNet, SubcircuitBlockSpec
from yuanmeng_mcp.models.project import DiagnosticItem, RobotSpecInput
from yuanmeng_mcp.solvers.circuit import CircuitComposeInput, compose_circuit
from yuanmeng_mcp.solvers.erc import run_erc
from yuanmeng_mcp.solvers.kinematics import KinematicsInput, solve_kinematics_and_power

MANDATORY_BLOCKS = [
    "power_input_2s_usb_iso",
    "buck_servo_dual_5v",
    "buck_logic_3v3",
    "mcu_esp32s3_wroom_core",
    "servo_pca9685_8ch_split",
]


@pytest.fixture(scope="module")
def catalog() -> CatalogRepository:
    return CatalogRepository.load_default()


def _make_kinematics(catalog: CatalogRepository):
    return solve_kinematics_and_power(
        KinematicsInput(
            spec=RobotSpecInput(name="pet", target_length_mm=120.0, target_width_mm=80.0),
            actuator_id="mg90s",
            battery_id="lipo_2s_800mah_20c_xt30",
            hip_spacing_x_mm=84.0,
            hip_spacing_y_mm=64.0,
            thigh_length_mm=45.0,
            shin_length_mm=48.0,
        ),
        catalog,
    )


def test_missing_upstream_kinematics_returns_structured_error(
    tmp_path: Path, catalog: CatalogRepository
) -> None:
    """Review Focus #1: missing or failed upstream kinematics blocks composition cleanly."""
    res_none = compose_circuit(
        CircuitComposeInput(block_ids=MANDATORY_BLOCKS),
        None,
        catalog,
        tmp_path / "none_case",
    )
    assert res_none.circuit is None
    assert res_none.bom_count == 0
    assert res_none.passive_count == 0
    assert res_none.net_count == 0
    assert res_none.artifact_paths == {}
    assert any(e.code == "UPSTREAM_STAGE_INVALID" and e.severity == "error" for e in res_none.errors)
    assert (tmp_path / "none_case").exists()

    kin_ok = _make_kinematics(catalog)
    kin_bad = kin_ok.model_copy(
        update={
            "errors": [
                DiagnosticItem(
                    code="TORQUE_INSUFFICIENT",
                    severity="error",
                    message="Injected upstream kinematics failure",
                )
            ]
        }
    )
    res_err = compose_circuit(
        CircuitComposeInput(block_ids=MANDATORY_BLOCKS),
        kin_bad,
        catalog,
        tmp_path / "err_case",
    )
    assert res_err.circuit is None
    assert any(e.code == "UPSTREAM_STAGE_INVALID" for e in res_err.errors)


def test_golden_gpio_default_compose_idempotent_and_writes_artifacts(
    tmp_path: Path, catalog: CatalogRepository
) -> None:
    """Review Focus #3 + B1 golden GPIO fallback + deterministic artifacts + EE review banner."""
    kin = _make_kinematics(catalog)
    inp1 = CircuitComposeInput(block_ids=MANDATORY_BLOCKS)
    inp2 = CircuitComposeInput(block_ids=list(reversed(MANDATORY_BLOCKS)) + ["buck_logic_3v3"])

    dir1 = tmp_path / "run1"
    dir2 = tmp_path / "run2"
    res1 = compose_circuit(inp1, kin, catalog, dir1)
    res2 = compose_circuit(inp2, kin, catalog, dir2)

    assert res1.errors == []
    assert res2.errors == []
    assert res1.circuit is not None
    assert res2.circuit is not None

    assert res1.bom_count == res2.bom_count == len(res1.circuit.components)
    assert res1.passive_count == res2.passive_count
    assert res1.passive_count > 10
    assert res1.net_count == res2.net_count == len(res1.circuit.nets)

    assert [c.refdes for c in res1.circuit.components] == [
        c.refdes for c in res2.circuit.components
    ]
    assert [n.name for n in res1.circuit.nets] == [n.name for n in res2.circuit.nets]
    assert [b.model_dump() for b in res1.circuit.signal_bindings] == [
        b.model_dump() for b in res2.circuit.signal_bindings
    ]

    # Verify golden defaults applied cleanly
    bindings = {b.port_key: b.mcu_gpio for b in res1.circuit.signal_bindings}
    assert bindings == {
        "power_input_2s_usb_iso.VBAT_ADC": "GPIO1",
        "servo_pca9685_8ch_split.I2C_SDA": "GPIO41",
        "servo_pca9685_8ch_split.I2C_SCL": "GPIO42",
        "servo_pca9685_8ch_split.OE_CTRL": "GPIO21",
    }

    # Verify all 4 artifacts exist and are identical across canonicalized retries
    for name in ("bom.csv", "netlist.json", "pinmap.md", "schematic_graph.json"):
        p1 = dir1 / name
        p2 = dir2 / name
        assert p1.exists()
        assert p2.exists()
        assert p1.read_text(encoding="utf-8") == p2.read_text(encoding="utf-8")
        assert res1.artifact_paths[name] == str(p1)

    assert "待电子工程师复核" in res1.verification_banner

    # Validate bom.csv structure and review notice
    bom_text = (dir1 / "bom.csv").read_text(encoding="utf-8")
    assert "待电子工程师复核" in bom_text
    with (dir1 / "bom.csv").open("r", encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == res1.bom_count
    assert list(rows[0].keys()) == [
        "RefDes",
        "Block",
        "Value",
        "Package",
        "ComponentID",
        "Role",
        "ProcurementRef",
        "DatasheetVerified",
        "VerificationStatus",
    ]

    # Validate pinmap.md carries review notice and no error guard_status
    pinmap_text = (dir1 / "pinmap.md").read_text(encoding="utf-8")
    assert "待电子工程师复核" in pinmap_text
    assert all(row.guard_status != "error" for row in res1.circuit.pin_rows)

    # Validate netlist.json & schematic_graph.json parity for Task 6 elkjs
    netlist_data = json.loads((dir1 / "netlist.json").read_text(encoding="utf-8"))
    graph_data = json.loads((dir1 / "schematic_graph.json").read_text(encoding="utf-8"))
    assert "待电子工程师复核" in graph_data["verification_banner"]
    assert [b["id"] for b in graph_data["blocks"]] == MANDATORY_BLOCKS

    graph_nets: set[str] = set()
    for blk in graph_data["blocks"]:
        port_ids: set[str] = set()
        node_ids: set[str] = set()
        for node in blk["nodes"]:
            assert node["width"] > 0 and node["height"] > 0
            assert node["symbol_kind"] in {
                "ic_box",
                "resistor",
                "capacitor",
                "inductor",
                "diode",
                "led",
                "power",
                "gnd",
            }
            node_ids.add(node["id"])
            for port in node["ports"]:
                assert port["id"] not in port_ids, f"Duplicate port id {port['id']}"
                port_ids.add(port["id"])
        for edge in blk["edges"]:
            graph_nets.add(edge["net"])
            assert len(edge["sources"]) == 1 and len(edge["targets"]) == 1
            assert edge["sources"][0].split(".", 1)[0] != edge["targets"][0].split(".", 1)[0]
            for endpoint in [*edge["sources"], *edge["targets"]]:
                assert endpoint in port_ids
        for lbl in blk["net_labels"]:
            graph_nets.add(lbl["net"])
            assert lbl["port_id"] in port_ids

    netlist_names = {n["name"] for n in netlist_data["nets"]}
    assert netlist_names == graph_nets


def test_esp32_forbidden_pins_and_override_collision_hard_blocked(
    tmp_path: Path, catalog: CatalogRepository
) -> None:
    """Spec §6.3 hard blocks on Octal-PSRAM, strapping, reserved, ADC2 + Review Focus #4."""
    kin = _make_kinematics(catalog)
    for bad_pin, expected_code in [
        ("GPIO35", "MCU_PIN_FORBIDDEN"),
        ("GPIO36", "MCU_PIN_FORBIDDEN"),
        ("GPIO37", "MCU_PIN_FORBIDDEN"),
        ("GPIO0", "MCU_STRAPPING_FORBIDDEN"),
        ("GPIO3", "MCU_STRAPPING_FORBIDDEN"),
        ("GPIO45", "MCU_STRAPPING_FORBIDDEN"),
        ("GPIO46", "MCU_STRAPPING_FORBIDDEN"),
        ("GPIO19", "MCU_PIN_RESERVED"),
        ("GPIO43", "MCU_PIN_RESERVED"),
        ("GPIO99", "MCU_PIN_UNKNOWN"),
    ]:
        res = compose_circuit(
            CircuitComposeInput(
                block_ids=MANDATORY_BLOCKS,
                signal_overrides={"servo_pca9685_8ch_split.OE_CTRL": bad_pin},
            ),
            kin,
            catalog,
            tmp_path / f"bad_{bad_pin}",
        )
        assert any(
            e.code == expected_code and e.severity == "error" for e in res.errors
        ), f"Expected {expected_code} for {bad_pin}, got {res.errors}"

    # ADC2 pin rejected for VBAT_ADC (requires ADC1)
    res_adc2 = compose_circuit(
        CircuitComposeInput(
            block_ids=MANDATORY_BLOCKS,
            signal_overrides={"power_input_2s_usb_iso.VBAT_ADC": "GPIO15"},
        ),
        kin,
        catalog,
        tmp_path / "adc2_case",
    )
    assert any(e.code == "MCU_ADC1_REQUIRED" and e.severity == "error" for e in res_adc2.errors)

    # Colliding partial override onto golden I2C_SDA pin
    golden_sda = catalog.get_mcu_pin_table().golden_defaults[
        "servo_pca9685_8ch_split.I2C_SDA"
    ]
    res_dup = compose_circuit(
        CircuitComposeInput(
            block_ids=MANDATORY_BLOCKS,
            signal_overrides={"servo_pca9685_8ch_split.OE_CTRL": golden_sda},
        ),
        kin,
        catalog,
        tmp_path / "dup_case",
    )
    assert any(e.code == "GPIO_CONFLICT" and e.severity == "error" for e in res_dup.errors)


def test_erc_unit_fault_injection_catches_dirty_rail_and_ams1117_thermal(
    tmp_path: Path, catalog: CatalogRepository
) -> None:
    """Pure Pydantic model_copy fault injection into run_erc (no test hooks in prod code)."""
    kin = _make_kinematics(catalog)
    base = compose_circuit(
        CircuitComposeInput(block_ids=MANDATORY_BLOCKS),
        kin,
        catalog,
        tmp_path,
    ).circuit
    assert base is not None

    dirty_net = [
        n.model_copy(update={"pins": [*n.pins, "U_MAX98357A.VDD"]})
        if n.name == "+5V_SERVO_L"
        else n
        for n in base.nets
    ]
    mutated = base.model_copy(
        update={
            "nets": dirty_net,
            "ldo_checks": [
                {"refdes": "U_AMS1117", "v_in_max": 8.4, "v_out": 3.3, "i_load_a": 0.45}
            ],
        }
    )
    diags = run_erc(
        mutated,
        catalog.get_mcu_pin_table(),
        catalog.get_battery("lipo_2s_800mah_20c_xt30"),
        catalog.get_actuator("mg90s"),
    )
    codes = {d.code for d in diags if d.severity == "error"}
    assert "DIRTY_SERVO_RAIL_VIOLATION" in codes
    assert "LDO_THERMAL_EXCEEDED" in codes


def test_block_params_swap_right_angle_headers_and_ph20(
    tmp_path: Path, catalog: CatalogRepository
) -> None:
    """block_params substitutes right-angle 1x3P servo headers and PH2.0 battery connector."""
    kin = _make_kinematics(catalog)
    res = compose_circuit(
        CircuitComposeInput(
            block_ids=MANDATORY_BLOCKS,
            block_params={
                "servo_pca9685_8ch_split": {"header_orientation": "right_angle"},
                "power_input_2s_usb_iso": {"battery_connector": "PH2.0"},
            },
        ),
        kin,
        catalog,
        tmp_path,
    )
    assert res.errors == []
    assert res.circuit is not None

    by_local = {(c.block_id, c.local_ref): c for c in res.circuit.components}
    j_bat = by_local[("power_input_2s_usb_iso", "J_BAT")]
    assert j_bat.component_id == "conn_ph20_2p"
    assert j_bat.value == "B2B-PH-K-S"

    servo_headers = [
        c
        for c in res.circuit.components
        if c.block_id == "servo_pca9685_8ch_split" and c.local_ref.startswith("J_SRV_")
    ]
    assert len(servo_headers) == 8
    assert all(h.component_id == "conn_pinheader_1x03_ra" for h in servo_headers)
    assert all(h.value == "1x3P-2.54-RA" for h in servo_headers)

    with (tmp_path / "bom.csv").open("r", encoding="utf-8", newline="") as f:
        bom_rows = list(csv.DictReader(f))
    bom_ids = {r["ComponentID"] for r in bom_rows}
    assert "conn_ph20_2p" in bom_ids
    assert "conn_pinheader_1x03_ra" in bom_ids
    assert "conn_xt30pw_m" not in bom_ids
    assert "conn_pinheader_1x03_vert" not in bom_ids


def test_erc_catches_power_short_oe_unprotected_and_i2c_pullup_missing(
    tmp_path: Path, catalog: CatalogRepository
) -> None:
    """ERC detects GND/cross-domain power shorts, unprotected PCA9685 OE, and missing I2C pull-ups."""
    kin = _make_kinematics(catalog)
    base = compose_circuit(
        CircuitComposeInput(block_ids=MANDATORY_BLOCKS),
        kin,
        catalog,
        tmp_path,
    ).circuit
    assert base is not None

    mcu = catalog.get_mcu_pin_table()
    bat = catalog.get_battery("lipo_2s_800mah_20c_xt30")
    act = catalog.get_actuator("mg90s")

    # 1. Power/GND short & cross-domain short
    by_local = {(c.block_id, c.local_ref): c for c in base.components}
    mcu_ref = by_local[("mcu_esp32s3_wroom_core", "U_MCU")].refdes
    buck_l_ref = by_local[("buck_servo_dual_5v", "U_BUCK_L")].refdes
    short_nets = [
        n.model_copy(update={"pins": [*n.pins, f"{mcu_ref}.1", f"{buck_l_ref}.VIN"]})
        if n.name == "+3V3"
        else n
        for n in base.nets
    ]
    short_diags = run_erc(base.model_copy(update={"nets": short_nets}), mcu, bat, act)
    assert any(d.code == "POWER_SHORT" and d.severity == "error" for d in short_diags)

    # 2. PCA9685 OE missing pull-up resistor
    r_oe_ref = by_local[("servo_pca9685_8ch_split", "R_OE_PU")].refdes
    r_sda_ref = by_local[("servo_pca9685_8ch_split", "R_I2C_SDA_PU")].refdes
    broken_nets = []
    for n in base.nets:
        if n.name == "PCA_OE_CTRL":
            broken_nets.append(
                n.model_copy(update={"pins": [p for p in n.pins if not p.startswith(f"{r_oe_ref}.")]})
            )
        elif n.name == "I2C_SDA":
            broken_nets.append(
                n.model_copy(update={"pins": [p for p in n.pins if not p.startswith(f"{r_sda_ref}.")]})
            )
        else:
            broken_nets.append(n)
    pullup_diags = run_erc(base.model_copy(update={"nets": broken_nets}), mcu, bat, act)
    pullup_codes = {d.code for d in pullup_diags if d.severity == "error"}
    assert "PCA9685_OE_UNPROTECTED" in pullup_codes
    assert "I2C_PULLUP_MISSING" in pullup_codes


def test_i2c_shared_bus_allows_distinct_addresses_and_blocks_address_collision(
    tmp_path: Path, catalog: CatalogRepository
) -> None:
    """Two blocks can share I2C SDA/SCL GPIOs iff roles match and 7-bit addresses differ."""
    kin = _make_kinematics(catalog)
    mcu = catalog.get_mcu_pin_table()
    bat = catalog.get_battery("lipo_2s_800mah_20c_xt30")
    act = catalog.get_actuator("mg90s")

    # Build a synthetic optional sensor block on I2C using existing catalog components
    sensor_blk_ok = SubcircuitBlockSpec(
        block_id="sensor_imu_i2c",
        name="Synthetic I2C Sensor Block",
        mandatory=False,
        source_reference="Test Reference",
        datasheet_url="https://example.com/imu.pdf",
        datasheet_page="p. 1",
        datasheet_verified=True,
        verification_status="ee_verified",
        internal_components=[
            {"local_ref": "R_IMU_PU", "component_id": "res_10k_0603", "role": "Test resistor"},
        ],
        internal_nets=[
            BlockInternalNet(name="+3V3", pins=["R_IMU_PU.1"], power_domain="3V3"),
            BlockInternalNet(name="IMU_SIG", pins=["R_IMU_PU.2"], power_domain="3V3"),
        ],
        external_ports=[
            BlockExternalPort(
                port_name="I2C_SDA",
                pin_ref="R_IMU_PU.2",
                port_kind="signal",
                required_capability="I2C",
                power_domain="3V3",
                i2c_address_7bit="0x68",
            ),
        ],
    )
    ext_catalog = catalog.with_overrides(blocks={"sensor_imu_i2c": sensor_blk_ok})

    res_ok = compose_circuit(
        CircuitComposeInput(
            block_ids=[*MANDATORY_BLOCKS, "sensor_imu_i2c"],
            signal_overrides={"sensor_imu_i2c.I2C_SDA": "GPIO41"},
        ),
        kin,
        ext_catalog,
        tmp_path / "shared_ok",
    )
    assert res_ok.errors == []

    # Now collide 7-bit address 0x40 with PCA9685 on GPIO41
    assert res_ok.circuit is not None
    colliding_bindings = [
        b.model_copy(update={"i2c_address_7bit": "0x40"})
        if b.block_id == "sensor_imu_i2c"
        else b
        for b in res_ok.circuit.signal_bindings
    ]
    diags_addr = run_erc(
        res_ok.circuit.model_copy(update={"signal_bindings": colliding_bindings}),
        mcu,
        bat,
        act,
    )
    assert any(d.code == "I2C_ADDRESS_CONFLICT" and d.severity == "error" for d in diags_addr)


def test_dev_elkjs_layout_zero_overlap_and_zero_dropped_nets(
    tmp_path: Path, catalog: CatalogRepository
) -> None:
    """Dev-only Node 22+ elkjs CI check: zero AABB overlaps and zero dropped nets."""
    node_bin = shutil.which("node")
    assert node_bin is not None, "Node.js 22+ runtime is required for dev elkjs CI test"

    kin = _make_kinematics(catalog)
    art_dir = tmp_path / "circuit"
    res = compose_circuit(
        CircuitComposeInput(block_ids=MANDATORY_BLOCKS),
        kin,
        catalog,
        art_dir,
    )
    assert res.errors == []
    assert res.circuit is not None

    repo_root = Path(__file__).resolve().parents[1]
    script_path = repo_root / "tests" / "elk_ci" / "verify_schematic_graph.mjs"
    graph_path = art_dir / "schematic_graph.json"
    netlist_path = art_dir / "netlist.json"

    proc = subprocess.run(
        [node_bin, str(script_path), str(graph_path), str(netlist_path)],
        cwd=repo_root,
        capture_output=True,
        text=True,
        encoding="utf-8",
        check=False,
    )
    assert proc.returncode == 0, f"elkjs verify failed:\nSTDOUT: {proc.stdout}\nSTDERR: {proc.stderr}"
    assert "OK: 0 overlaps, 0 dropped nets" in proc.stdout

    # Negative test: strip one net from schematic_graph.json and confirm exit != 0
    graph_data = json.loads(graph_path.read_text(encoding="utf-8"))
    netlist_data = json.loads(netlist_path.read_text(encoding="utf-8"))
    dropped_net = netlist_data["nets"][0]["name"]
    for blk in graph_data["blocks"]:
        blk["edges"] = [e for e in blk["edges"] if e["net"] != dropped_net]
        blk["net_labels"] = [lbl for lbl in blk["net_labels"] if lbl["net"] != dropped_net]

    mutated_graph_path = tmp_path / "schematic_graph_dropped.json"
    mutated_graph_path.write_text(
        json.dumps(graph_data, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )

    neg_proc = subprocess.run(
        [node_bin, str(script_path), str(mutated_graph_path), str(netlist_path)],
        cwd=repo_root,
        capture_output=True,
        text=True,
        encoding="utf-8",
        check=False,
    )
    assert neg_proc.returncode != 0, "Expected non-zero exit when a net is dropped"
    assert dropped_net in neg_proc.stderr


def test_battery_connector_coherence_defaults_and_mismatch_warning(
    tmp_path: Path, catalog: CatalogRepository
) -> None:
    """Upstream battery.connector drives default J_BAT and mismatches emit BATTERY_CONNECTOR_MISMATCH."""
    kin_ph20 = solve_kinematics_and_power(
        KinematicsInput(
            spec=RobotSpecInput(name="pet_ph20", target_length_mm=120.0, target_width_mm=80.0),
            actuator_id="mg90s",
            battery_id="lipo_2s_1000mah_25c_ph20",
            hip_spacing_x_mm=84.0,
            hip_spacing_y_mm=64.0,
            thigh_length_mm=45.0,
            shin_length_mm=48.0,
        ),
        catalog,
    )
    assert kin_ph20.errors == []

    # (a) Default block_params={} automatically selects conn_ph20_2p with zero warnings.
    res_ph20 = compose_circuit(
        CircuitComposeInput(block_ids=MANDATORY_BLOCKS),
        kin_ph20,
        catalog,
        tmp_path / "ph20_default",
    )
    assert res_ph20.errors == []
    assert res_ph20.warnings == []
    assert res_ph20.circuit is not None
    by_local_ph20 = {(c.block_id, c.local_ref): c for c in res_ph20.circuit.components}
    assert by_local_ph20[("power_input_2s_usb_iso", "J_BAT")].component_id == "conn_ph20_2p"

    # (b) Explicit battery_connector='PH2.0' on an XT30 battery honors override and warns.
    kin_xt30 = _make_kinematics(catalog)
    res_mismatch = compose_circuit(
        CircuitComposeInput(
            block_ids=MANDATORY_BLOCKS,
            block_params={"power_input_2s_usb_iso": {"battery_connector": "PH2.0"}},
        ),
        kin_xt30,
        catalog,
        tmp_path / "xt30_override_ph20",
    )
    assert res_mismatch.errors == []
    assert res_mismatch.circuit is not None
    by_local_xt30 = {(c.block_id, c.local_ref): c for c in res_mismatch.circuit.components}
    assert by_local_xt30[("power_input_2s_usb_iso", "J_BAT")].component_id == "conn_ph20_2p"
    assert any(
        w.code == "BATTERY_CONNECTOR_MISMATCH"
        and w.severity == "warning"
        and w.field == "block_params.power_input_2s_usb_iso.battery_connector"
        for w in res_mismatch.warnings
    )


def test_block_params_rejects_unknown_keys_and_unhashable_values(
    tmp_path: Path, catalog: CatalogRepository
) -> None:
    """Unknown block_params keys and non-string/unhashable values return INVALID_BLOCK_PARAM cleanly."""
    kin = _make_kinematics(catalog)

    # 1. Unknown key typo on servo_pca9685_8ch_split
    res_typo = compose_circuit(
        CircuitComposeInput(
            block_ids=MANDATORY_BLOCKS,
            block_params={"servo_pca9685_8ch_split": {"orientation": "right_angle"}},
        ),
        kin,
        catalog,
        tmp_path / "typo_key",
    )
    assert res_typo.circuit is None
    assert any(
        e.code == "INVALID_BLOCK_PARAM"
        and e.severity == "error"
        and e.field == "block_params.servo_pca9685_8ch_split.orientation"
        for e in res_typo.errors
    )

    # 2. Unknown key on a block with no runtime-overridable parameters
    res_no_params = compose_circuit(
        CircuitComposeInput(
            block_ids=MANDATORY_BLOCKS,
            block_params={"buck_logic_3v3": {"v_out": "5.0"}},
        ),
        kin,
        catalog,
        tmp_path / "no_param_block",
    )
    assert res_no_params.circuit is None
    assert any(
        e.code == "INVALID_BLOCK_PARAM"
        and e.severity == "error"
        and e.field == "block_params.buck_logic_3v3.v_out"
        for e in res_no_params.errors
    )

    # 3. Unhashable list/dict values emit INVALID_BLOCK_PARAM instead of raising TypeError
    res_list = compose_circuit(
        CircuitComposeInput(
            block_ids=MANDATORY_BLOCKS,
            block_params={"servo_pca9685_8ch_split": {"header_orientation": ["right_angle"]}},
        ),
        kin,
        catalog,
        tmp_path / "unhashable_list",
    )
    assert res_list.circuit is None
    assert any(
        e.code == "INVALID_BLOCK_PARAM"
        and e.severity == "error"
        and e.field == "block_params.servo_pca9685_8ch_split.header_orientation"
        for e in res_list.errors
    )

    res_dict = compose_circuit(
        CircuitComposeInput(
            block_ids=MANDATORY_BLOCKS,
            block_params={"power_input_2s_usb_iso": {"battery_connector": {"bad": "PH2.0"}}},
        ),
        kin,
        catalog,
        tmp_path / "unhashable_dict",
    )
    assert res_dict.circuit is None
    assert any(
        e.code == "INVALID_BLOCK_PARAM"
        and e.severity == "error"
        and e.field == "block_params.power_input_2s_usb_iso.battery_connector"
        for e in res_dict.errors
    )

