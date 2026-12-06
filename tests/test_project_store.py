from __future__ import annotations

import io
import json
import sys
from pathlib import Path

import pytest

from yuanmeng_mcp.logging_config import configure_stderr_logging
from yuanmeng_mcp.models.catalog import (
    ActuatorSpec,
    BatterySpec,
    BlockComponentInstance,
    BlockExternalPort,
    BlockInternalNet,
    ComponentSpec,
    McuPinRule,
    McuPinTable,
    PinSpec,
    SubcircuitBlockSpec,
)
from yuanmeng_mcp.models.project import DiagnosticItem, RobotSpecInput
from yuanmeng_mcp.store import ProjectStore


@pytest.mark.parametrize(
    "bad_id",
    ["../escape", "a/b", "a\\b", "pet:v1", "CON", "con", "PRN", "AUX", "NUL", "COM1", "LPT9", "pet*", ""],
)
def test_project_id_rejects_traversal_and_windows_illegal_names(
    tmp_path: Path, bad_id: str
) -> None:
    store = ProjectStore(tmp_path)
    with pytest.raises(ValueError, match="Invalid project_id"):
        store.validate_project_id(bad_id)


def test_utf8_roundtrip_and_staleness_dag_propagation(tmp_path: Path) -> None:
    store = ProjectStore(tmp_path)
    state = store.load_or_create("pet_demo_01")
    assert set(state.stages.keys()) == {
        "spec",
        "kinematics_power",
        "circuit",
        "pcb_form",
        "mech_assembly",
        "preview_export",
    }
    assert all(env.status == "empty" for env in state.stages.values())

    spec = RobotSpecInput(
        name="四足桌宠测试",
        target_length_mm=140.0,
        target_width_mm=95.0,
        budget_cny=350.0,
        optional_features=["imu", "oled"],
    )
    digest_spec = store.compute_digest(spec)
    staled_spec = store.save_stage(
        state,
        "spec",
        spec,
        digest_spec,
        errors=[],
        warnings=[],
    )
    assert staled_spec == []
    assert state.stages["spec"].revision == 1
    assert state.stages["spec"].status == "valid"

    for stage_name, payload in [
        ("kinematics_power", {"total_mass_g": 280.0}),
        ("circuit", {"net_count": 12}),
        ("pcb_form", {"board_w_mm": 60.0}),
        ("mech_assembly", {"parts": ["top_shell"]}),
    ]:
        staled = store.save_stage(
            state,
            stage_name,  # type: ignore[arg-type]
            payload,
            store.compute_digest(payload),
            errors=[],
            warnings=[],
        )
        assert staled == []

    # Update kinematics_power -> circuit, pcb_form, mech_assembly become stale;
    # preview_export remains empty and spec stays valid.
    new_kp = {"total_mass_g": 310.0}
    staled = store.save_stage(
        state,
        "kinematics_power",
        new_kp,
        store.compute_digest(new_kp),
        errors=[],
        warnings=[
            DiagnosticItem(
                code="MASS_HIGH",
                severity="warning",
                message="质量接近上限",
                field="total_mass_g",
            )
        ],
    )
    assert set(staled) == {"circuit", "pcb_form", "mech_assembly"}
    assert state.stages["kinematics_power"].revision == 2
    assert state.stages["kinematics_power"].status == "valid"
    assert state.stages["spec"].status == "valid"
    assert state.stages["circuit"].status == "stale"
    assert state.stages["pcb_form"].status == "stale"
    assert state.stages["mech_assembly"].status == "stale"
    assert state.stages["preview_export"].status == "empty"

    reloaded = store.load_or_create("pet_demo_01")
    assert reloaded.stages["spec"].data["name"] == "四足桌宠测试"
    assert reloaded.stages["kinematics_power"].revision == 2
    assert reloaded.stages["circuit"].status == "stale"
    assert reloaded.stages["pcb_form"].status == "stale"
    assert reloaded.stages["mech_assembly"].status == "stale"
    assert reloaded.stages["preview_export"].status == "empty"

    raw_json = (store.project_dir("pet_demo_01") / "project.json").read_text(
        encoding="utf-8"
    )
    parsed = json.loads(raw_json)
    assert parsed["stages"]["spec"]["data"]["name"] == "四足桌宠测试"


def test_stderr_logging_never_writes_to_stdout(monkeypatch: pytest.MonkeyPatch) -> None:
    fake_stdout = io.StringIO()
    fake_stderr = io.StringIO()
    monkeypatch.setattr(sys, "stdout", fake_stdout)
    monkeypatch.setattr(sys, "stderr", fake_stderr)

    logger = configure_stderr_logging("INFO")
    logger_again = configure_stderr_logging("DEBUG")
    assert logger is logger_again
    assert len(logger.handlers) == 1
    assert logger.propagate is False

    logger.info("中文日志输出测试")

    assert fake_stdout.getvalue() == ""
    assert "中文日志输出测试" in fake_stderr.getvalue()


def test_save_stage_failed_status_and_canonical_digest(tmp_path: Path) -> None:
    store = ProjectStore(tmp_path)
    state = store.load_or_create("pet_fail_01")

    assert store.compute_digest({"b": 2, "a": 1}) == store.compute_digest(
        {"a": 1, "b": 2}
    )
    spec = RobotSpecInput(name="测试", target_length_mm=120.0, target_width_mm=80.0)
    assert store.compute_digest(spec) == store.compute_digest(spec.model_dump())

    staled = store.save_stage(
        state,
        "spec",
        spec,
        store.compute_digest(spec),
        errors=[
            DiagnosticItem(
                code="SPEC_INVALID",
                severity="error",
                message="尺寸超限",
                field="target_length_mm",
                suggestion="减小长度",
            )
        ],
        warnings=[],
    )
    assert staled == []
    assert state.stages["spec"].status == "failed"
    assert state.stages["spec"].revision == 1


def test_catalog_models_enforce_provenance_defaults() -> None:
    actuator = ActuatorSpec(
        id="mg90s",
        model_name="MG90S",
        voltage_range_v=(4.8, 6.0),
        torque_kg_cm_by_v={"4.8": 1.8, "6.0": 2.2},
        idle_ma=10.0,
        run_ma=250.0,
        stall_ma_by_v={"4.8": 650.0, "6.0": 800.0},
        mass_g=13.4,
        body_dims_mm=(22.8, 12.2, 28.5),
        mounting_ear_spec={"hole_spacing_mm": 27.5},
        horn_axis_offset_mm=6.0,
        connector_type="JR_3pin",
        cable_length_mm=180.0,
        procurement_ref="LCSC-ACT-MG90S",
        datasheet_url="https://example.com/mg90s.pdf",
        datasheet_page="p.1",
        datasheet_verified=True,
    )
    battery = BatterySpec(
        id="lipo_2s_850",
        model_name="2S-850mAh",
        cells_s=2,
        capacity_ah=0.85,
        c_rate=25.0,
        v_min=6.4,
        v_nom=7.4,
        v_max=8.4,
        dims_mm=(55.0, 30.0, 15.0),
        connector="XT30",
        mass_g=48.0,
        procurement_ref="LCSC-BAT-2S850",
        datasheet_url="https://example.com/bat.pdf",
        datasheet_page="p.1",
        datasheet_verified=False,
    )
    comp = ComponentSpec(
        id="res_10k_0603",
        category="resistor",
        symbol_kind="resistor",
        value="10k",
        package="0603",
        kicad_footprint_ref="Resistor_SMD:R_0603_1608Metric",
        footprint_pad_count=2,
        courtyard_mm=(2.5, 1.4, 0.5),
        model_3d_source="builtin",
        pins=[
            PinSpec(pin_num="1", pin_name="1", electrical_type="passive"),
            PinSpec(pin_num="2", pin_name="2", electrical_type="passive"),
        ],
        procurement_ref="C25804",
        datasheet_url="https://example.com/r0603.pdf",
        datasheet_page="p.2",
        datasheet_verified=True,
    )
    mcu = McuPinTable(
        mcu_id="esp32s3_wroom1",
        datasheet_url="https://example.com/esp32s3.pdf",
        datasheet_page="p.12",
        datasheet_verified=True,
        pins=[
            McuPinRule(
                gpio="GPIO1",
                pin_num="39",
                capabilities=["PWM", "ADC1_CH0"],
                adc_unit="ADC1",
            )
        ],
        golden_defaults={"servo_fl_hip": "GPIO1"},
    )
    block = SubcircuitBlockSpec(
        block_id="blk_pullup",
        name="I2C Pullup",
        mandatory=False,
        source_reference="Vendor AppNote AN-100",
        datasheet_url="https://example.com/an100.pdf",
        datasheet_page="p.4",
        datasheet_verified=False,
        internal_components=[
            BlockComponentInstance(local_ref="R1", component_id="res_10k_0603", role="pullup")
        ],
        internal_nets=[BlockInternalNet(name="VCC_3V3", pins=["R1.1"], power_domain="3V3")],
        external_ports=[
            BlockExternalPort(
                port_name="SDA",
                pin_ref="R1.2",
                port_kind="signal",
                required_capability="I2C",
            )
        ],
    )
    assert actuator.id == "mg90s"
    assert battery.connector == "XT30"
    assert len(comp.pins) == 2
    assert mcu.golden_defaults["servo_fl_hip"] == "GPIO1"
    assert block.verification_status == "vendor_ref_pending_ee_review"
