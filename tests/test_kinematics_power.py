"""Tests for 8-DOF kinematics, body cavity derivation, and 5-rule power validator."""

from __future__ import annotations

import math
from pathlib import Path

import pytest
from pydantic import ValidationError

from yuanmeng_mcp.catalog.loader import CatalogRepository
from yuanmeng_mcp.models.catalog import BatterySpec
from yuanmeng_mcp.models.project import RobotSpecInput
from yuanmeng_mcp.server import YuanmengService
from yuanmeng_mcp.solvers.kinematics import (
    KinematicsInput,
    solve_kinematics_and_power,
)
from yuanmeng_mcp.solvers.power import (
    LdoCheckInput,
    PowerRailInput,
    compute_power_budget,
    validate_power_tree,
)


@pytest.fixture(scope="module")
def catalog() -> CatalogRepository:
    return CatalogRepository.load_default()


def _base_spec(length_mm: float = 120.0, width_mm: float = 70.0) -> RobotSpecInput:
    return RobotSpecInput(
        name="yuanmeng_v1",
        target_length_mm=length_mm,
        target_width_mm=width_mm,
    )


def test_kinematics_derives_body_cavity_and_swept_lever_arm(
    catalog: CatalogRepository,
) -> None:
    inp = KinematicsInput(
        spec=_base_spec(length_mm=120.0, width_mm=70.0),
        actuator_id="mg90s",
        battery_id="lipo_2s_800mah_20c_xt30",
        hip_spacing_x_mm=100.0,
        hip_spacing_y_mm=60.0,
        thigh_length_mm=45.0,
        shin_length_mm=48.0,
    )
    res = solve_kinematics_and_power(inp, catalog)

    assert res.actuator_id == "mg90s"
    assert res.battery_id == "lipo_2s_800mah_20c_xt30"
    assert res.errors == []
    assert [j.name for j in res.joint_tree] == [
        "fl_hip_joint",
        "fl_knee_joint",
        "fr_hip_joint",
        "fr_knee_joint",
        "rl_hip_joint",
        "rl_knee_joint",
        "rr_hip_joint",
        "rr_knee_joint",
    ]
    assert all(j.axis == (0.0, 1.0, 0.0) for j in res.joint_tree)
    assert {"stand", "max_forward", "max_backward", "crouch"}.issubset(res.poses_deg.keys())
    assert len(res.transition_pairs) == 4

    env = res.body_envelope
    # outer_length_mm = max(120, 100 + 22.8 + 10) = 132.8
    assert env.outer_length_mm == pytest.approx(132.8)
    # outer_width_mm = max(70, 60 + 12.2 + 6) = 78.2
    assert env.outer_width_mm == pytest.approx(78.2)
    assert env.min_height_mm > 30.0
    # pcb_cavity_x = 132.8 - 8 - 12 = 112.8; pcb_cavity_y = max(32, 60 - 12.2 - 4) = 43.8
    assert env.pcb_cavity_max_mm[0] == pytest.approx(112.8)
    assert env.pcb_cavity_max_mm[1] == pytest.approx(43.8)
    assert env.pcb_cavity_max_mm[0] < env.outer_length_mm
    assert env.pcb_cavity_max_mm[1] < env.outer_width_mm

    assert res.com_xy_mm == (0.0, 0.0)
    assert res.max_lever_arm_mm > 50.0
    assert res.actuator_torque_kg_cm == pytest.approx(2.0)
    assert res.required_torque_kg_cm <= res.actuator_torque_kg_cm
    assert res.power_budget.battery_max_discharge_a == pytest.approx(16.0)
    assert res.power_budget.i_bat_peak_total_a > 0.0


def test_long_legs_fail_sg90_and_pass_after_mg92b_upgrade(
    catalog: CatalogRepository,
) -> None:
    sg90_inp = KinematicsInput(
        spec=_base_spec(length_mm=130.0, width_mm=75.0),
        actuator_id="sg90",
        battery_id="lipo_2s_800mah_20c_xt30",
        hip_spacing_x_mm=105.0,
        hip_spacing_y_mm=64.0,
        thigh_length_mm=60.0,
        shin_length_mm=65.0,
    )
    sg90_res = solve_kinematics_and_power(sg90_inp, catalog)
    error_codes = [e.code for e in sg90_res.errors]
    assert "TORQUE_INSUFFICIENT" in error_codes
    assert sg90_res.required_torque_kg_cm > sg90_res.actuator_torque_kg_cm

    mg92b_inp = sg90_inp.model_copy(update={"actuator_id": "mg92b"})
    mg92b_res = solve_kinematics_and_power(mg92b_inp, catalog)
    assert "TORQUE_INSUFFICIENT" not in [e.code for e in mg92b_res.errors]
    assert mg92b_res.errors == []
    assert mg92b_res.required_torque_kg_cm <= mg92b_res.actuator_torque_kg_cm


def test_transition_sweep_finds_larger_lever_arm_than_endpoints(
    catalog: CatalogRepository,
) -> None:
    """Mid-transition frame (60 deg, 0 deg) unfolds to a much larger reach than both endpoints."""
    joints = [
        "fl_hip_joint",
        "fl_knee_joint",
        "fr_hip_joint",
        "fr_knee_joint",
        "rl_hip_joint",
        "rl_knee_joint",
        "rr_hip_joint",
        "rr_knee_joint",
    ]

    def _uniform_pose(hip_deg: float, knee_deg: float) -> dict[str, float]:
        pose: dict[str, float] = {}
        for j in joints:
            pose[j] = hip_deg if j.endswith("_hip_joint") else knee_deg
        return pose

    # At A=(60, -115): x_foot ~ 0mm, |x_foot - x_knee| = 48*sin(55) ~ 39.3mm
    # At B=(60, +115): x_foot = 45*sin(60) + 48*sin(175) ~ 43.2mm
    # Midpoint at t=0.5 is (60, 0): x_foot = (45 + 48)*sin(60) ~ 80.5mm!
    poses = {
        "stand": _uniform_pose(25.0, -50.0),
        "max_forward": _uniform_pose(60.0, -115.0),
        "max_backward": _uniform_pose(60.0, 115.0),
        "crouch": _uniform_pose(30.0, -60.0),
    }

    inp = KinematicsInput(
        spec=_base_spec(length_mm=125.0, width_mm=72.0),
        actuator_id="mg92b",
        battery_id="lipo_2s_800mah_20c_xt30",
        hip_spacing_x_mm=100.0,
        hip_spacing_y_mm=60.0,
        thigh_length_mm=45.0,
        shin_length_mm=48.0,
        poses_deg=poses,
    )
    res = solve_kinematics_and_power(inp, catalog)

    # Endpoint max lever arm across all 4 preset poses is ~43.2 mm,
    # whereas 5-degree sweep hits (60, 0) ~ 80.5 mm.
    assert res.max_lever_arm_mm > 78.0


def test_power_tree_validator_enforces_all_five_hard_rules(
    catalog: CatalogRepository,
) -> None:
    mg92b = catalog.get_actuator("mg92b")
    bat_ok = catalog.get_battery("lipo_2s_800mah_20c_xt30")

    clean_rails = [
        PowerRailInput(
            net="+5V_SERVO_L",
            v_out=5.03,
            i_cont_a=6.0,
            i_ocp_min_a=6.6,
            duty_max=0.85,
            efficiency=0.88,
            servo_count=4,
        ),
        PowerRailInput(
            net="+5V_SERVO_R",
            v_out=5.03,
            i_cont_a=6.0,
            i_ocp_min_a=6.6,
            duty_max=0.85,
            efficiency=0.88,
            servo_count=4,
        ),
        PowerRailInput(
            net="+3V3",
            v_out=3.3,
            i_cont_a=2.0,
            i_ocp_min_a=2.5,
            duty_max=0.80,
            efficiency=0.86,
            servo_count=0,
            i_logic_peak_a=0.5,
        ),
    ]
    clean_loads = {
        "+5V_SERVO_L": [
            "U_BUCK_L",
            "R_FB_TOP_L",
            "R5",
            "C_OUT_SOLID_L",
            "L_SERVO_L",
            "FB_L",
            "F1",
            "TP_5V_L",
            "J_SRV_L0",
            "J_SERVO_L1",
        ],
        "+5V_SERVO_R": ["U_BUCK_R", "C_OUT_MLCC_R1", "L_SERVO_R", "J_SRV_R0"],
    }
    assert validate_power_tree(clean_rails, [], clean_loads, bat_ok, mg92b) == []

    # Rule 1a & 1b: continuous current < 1.25 * i_run_sum AND ocp <= stall
    weak_rail = [
        PowerRailInput(
            net="+5V_SERVO_L",
            v_out=5.03,
            i_cont_a=1.1,  # 4 * 0.25 * 1.25 = 1.25 A -> fails
            i_ocp_min_a=3.4,  # 4 * 0.85 = 3.4 A -> <= fails
            duty_max=0.85,
            efficiency=0.88,
            servo_count=4,
        )
    ]
    r1_diags = validate_power_tree(weak_rail, [], {}, bat_ok, mg92b)
    r1_codes = {d.code for d in r1_diags}
    assert "BUCK_CONT_CURRENT_INSUFFICIENT" in r1_codes
    assert "BUCK_OCP_BELOW_STALL" in r1_codes
    assert all(d.severity == "error" for d in r1_diags)

    # Rule 2: low-battery dropout check (v_min * duty_max < v_out + 0.3)
    dropout_rail = [
        PowerRailInput(
            net="+5V_SERVO_L",
            v_out=5.03,
            i_cont_a=6.0,
            i_ocp_min_a=6.6,
            duty_max=0.75,  # 6.6 * 0.75 = 4.95 < 5.33 -> fails
            efficiency=0.88,
            servo_count=4,
        )
    ]
    r2_diags = validate_power_tree(dropout_rail, [], {}, bat_ok, mg92b)
    assert "BUCK_DROPOUT_MARGIN" in {d.code for d in r2_diags}

    # Rule 3: LDO thermal dissipation cap ((v_in_max - v_out) * i_load > 0.5W)
    hot_ldo = [
        LdoCheckInput(refdes="U_LDO_3V3", v_in_max=8.4, v_out=3.3, i_load_a=0.3)
    ]
    r3_diags = validate_power_tree(clean_rails, hot_ldo, clean_loads, bat_ok, mg92b)
    assert [d.code for d in r3_diags] == ["LDO_THERMAL_EXCEEDED"]

    # Rule 4: dirty servo rail isolation
    for bad_ref in (
        "U_ESP32",
        "U_ESP32S3",
        "U_PCA9685",
        "U_MAX98357A",
        "U_OV2640",
        "CAM1",
        "U_IMU",
        "U_MPU6050",
        "U_UNKNOWN_IC",
    ):
        dirty_loads = {"+5V_servo_l": ["U_BUCK_L", "C_OUT_1", bad_ref]}
        r4_diags = validate_power_tree(clean_rails, [], dirty_loads, bat_ok, mg92b)
        assert [d.code for d in r4_diags] == ["DIRTY_SERVO_RAIL_VIOLATION"], bad_ref

    # Rule 5: battery discharge capability with power conversion at v_min
    weak_bat = bat_ok.model_copy(update={"capacity_ah": 0.4, "c_rate": 15.0})  # 6.0A max
    r5_diags = validate_power_tree(clean_rails, [], clean_loads, weak_bat, mg92b)
    assert "BATTERY_DISCHARGE_INSUFFICIENT" in {d.code for d in r5_diags}

    # Conservative logic default (1.65W) when no logic rail is passed
    servo_only = clean_rails[:2]
    summary_default = compute_power_budget(servo_only, bat_ok, mg92b)
    assert summary_default.logic_peak_a == pytest.approx(0.5)
    assert summary_default.i_bat_peak_total_a > (
        (2 * 5.03 * 4 * 0.85) / 0.88 / bat_ok.v_min
    )


def test_joint_limits_com_and_battery_envelope_diagnostics(
    catalog: CatalogRepository,
) -> None:
    # Joint limit exceeded + CoM outside support polygon (all feet pushed forward)
    bad_poses = {
        "stand": {
            "fl_hip_joint": 85.0,
            "fl_knee_joint": 0.0,
            "fr_hip_joint": 85.0,
            "fr_knee_joint": 0.0,
            "rl_hip_joint": 85.0,
            "rl_knee_joint": 0.0,
            "rr_hip_joint": 85.0,
            "rr_knee_joint": 0.0,
        },
        "max_forward": {
            "fl_hip_joint": 40.0,
            "fl_knee_joint": -20.0,
            "fr_hip_joint": 40.0,
            "fr_knee_joint": -20.0,
            "rl_hip_joint": 40.0,
            "rl_knee_joint": -20.0,
            "rr_hip_joint": 40.0,
            "rr_knee_joint": -20.0,
        },
        "max_backward": {
            "fl_hip_joint": -40.0,
            "fl_knee_joint": 20.0,
            "fr_hip_joint": -40.0,
            "fr_knee_joint": 20.0,
            "rl_hip_joint": -40.0,
            "rl_knee_joint": 20.0,
            "rr_hip_joint": -40.0,
            "rr_knee_joint": 20.0,
        },
        "crouch": {
            "fl_hip_joint": 30.0,
            "fl_knee_joint": -60.0,
            "fr_hip_joint": 30.0,
            "fr_knee_joint": -60.0,
            "rl_hip_joint": 30.0,
            "rl_knee_joint": -60.0,
            "rr_hip_joint": 30.0,
            "rr_knee_joint": -60.0,
        },
    }
    inp = KinematicsInput(
        spec=_base_spec(length_mm=50.0, width_mm=30.0),
        actuator_id="mg92b",
        battery_id="lipo_2s_1000mah_25c_ph20",
        hip_spacing_x_mm=30.0,  # too short for 58mm battery
        hip_spacing_y_mm=20.0,  # too narrow for 31mm battery
        thigh_length_mm=50.0,
        shin_length_mm=50.0,
        poses_deg=bad_poses,
    )
    res = solve_kinematics_and_power(inp, catalog)
    codes = {e.code for e in res.errors}
    assert "JOINT_LIMIT_EXCEEDED" in codes
    assert "COM_OUTSIDE_SUPPORT" in codes
    assert "BATTERY_ENVELOPE_TOO_LARGE" in codes


def test_narrow_envelope_emits_body_envelope_insufficient(
    catalog: CatalogRepository,
) -> None:
    inp = KinematicsInput(
        spec=_base_spec(length_mm=120.0, width_mm=20.0),
        actuator_id="mg92b",
        battery_id="lipo_2s_800mah_20c_xt30",
        hip_spacing_x_mm=100.0,
        hip_spacing_y_mm=10.0,  # outer_width_mm = 28.0 <= pcb_cavity_y = 32.0
        thigh_length_mm=45.0,
        shin_length_mm=48.0,
    )
    res = solve_kinematics_and_power(inp, catalog)
    assert res.body_envelope.outer_width_mm == pytest.approx(28.0)
    assert res.body_envelope.pcb_cavity_max_mm[1] == pytest.approx(32.0)
    assert "BODY_ENVELOPE_INSUFFICIENT" in {e.code for e in res.errors}


def test_physical_and_electrical_constraints_reject_zero_negative_and_non_finite(
    tmp_path: Path, catalog: CatalogRepository
) -> None:
    """Physical and electrical models reject <=0, out-of-range, and NaN/Inf inputs."""
    # RobotSpecInput
    for kwargs in (
        {"target_length_mm": 0.0, "target_width_mm": 70.0},
        {"target_length_mm": 120.0, "target_width_mm": -10.0},
        {"target_length_mm": float("nan"), "target_width_mm": 70.0},
        {"target_length_mm": 120.0, "target_width_mm": 70.0, "budget_cny": 0.0},
        {"target_length_mm": 120.0, "target_width_mm": 70.0, "budget_cny": float("nan")},
    ):
        with pytest.raises(ValidationError):
            RobotSpecInput(name="bad_spec", **kwargs)

    # KinematicsInput
    base_kin_kwargs = {
        "spec": _base_spec(),
        "actuator_id": "mg90s",
        "battery_id": "lipo_2s_800mah_20c_xt30",
        "hip_spacing_x_mm": 100.0,
        "hip_spacing_y_mm": 60.0,
        "thigh_length_mm": 45.0,
        "shin_length_mm": 48.0,
    }
    for bad_field, bad_val in (
        ("hip_spacing_x_mm", 0.0),
        ("hip_spacing_y_mm", float("inf")),
        ("thigh_length_mm", -15.0),
        ("shin_length_mm", 0.0),
        ("shin_length_mm", float("nan")),
    ):
        with pytest.raises(ValidationError):
            KinematicsInput(**{**base_kin_kwargs, bad_field: bad_val})

    # PowerRailInput
    base_rail_kwargs = {
        "net": "+5V_SERVO_L",
        "v_out": 5.03,
        "i_cont_a": 6.0,
        "i_ocp_min_a": 6.6,
        "duty_max": 0.85,
        "efficiency": 0.88,
        "servo_count": 4,
        "i_logic_peak_a": 0.0,
    }
    for bad_field, bad_val in (
        ("v_out", 0.0),
        ("i_cont_a", -1.0),
        ("i_ocp_min_a", float("nan")),
        ("duty_max", 0.0),
        ("duty_max", 1.1),
        ("efficiency", 0.0),
        ("efficiency", 1.05),
        ("efficiency", float("nan")),
        ("servo_count", -1),
        ("i_logic_peak_a", -0.1),
        ("i_logic_peak_a", float("inf")),
    ):
        with pytest.raises(ValidationError):
            PowerRailInput(**{**base_rail_kwargs, bad_field: bad_val})

    # LdoCheckInput
    for kwargs in (
        {"refdes": "U1", "v_in_max": 0.0, "v_out": 3.3, "i_load_a": 0.1},
        {"refdes": "U1", "v_in_max": 5.0, "v_out": float("nan"), "i_load_a": 0.1},
        {"refdes": "U1", "v_in_max": 5.0, "v_out": 3.3, "i_load_a": -0.05},
    ):
        with pytest.raises(ValidationError):
            LdoCheckInput(**kwargs)
    assert LdoCheckInput(refdes="U1", v_in_max=5.0, v_out=3.3, i_load_a=0.0).i_load_a == 0.0

    # BatterySpec
    base_bat_data = catalog.get_battery("lipo_2s_800mah_20c_xt30").model_dump()
    for bad_field, bad_val in (
        ("capacity_ah", 0.0),
        ("c_rate", -10.0),
        ("v_min", math.nan),
        ("v_nom", 0.0),
        ("v_max", math.inf),
    ):
        with pytest.raises(ValidationError):
            BatterySpec.model_validate({**base_bat_data, bad_field: bad_val})

    # YuanmengService returns structured INVALID_INPUT errors cleanly
    svc = YuanmengService(tmp_path)
    valid_service_kwargs = {
        "project_id": "invalid_num_guard",
        "name": "yuanmeng_pet",
        "target_length_mm": 120.0,
        "target_width_mm": 70.0,
        "actuator_id": "mg90s",
        "battery_id": "lipo_2s_800mah_20c_xt30",
        "hip_spacing_x_mm": 100.0,
        "hip_spacing_y_mm": 60.0,
        "thigh_length_mm": 45.0,
        "shin_length_mm": 48.0,
    }
    for bad_field, bad_val in (
        ("target_length_mm", 0.0),
        ("thigh_length_mm", -20.0),
        ("shin_length_mm", float("nan")),
        ("budget_cny", 0.0),
    ):
        res = svc.kinematics_and_power_solve(**{**valid_service_kwargs, bad_field: bad_val})
        assert res["status"] == "failed"
        assert res["revision"] == 0
        assert any(
            err["code"] == "INVALID_INPUT" and err["severity"] == "error"
            for err in res["errors"]
        )
