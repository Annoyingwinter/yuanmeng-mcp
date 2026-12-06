"""8-DOF mammal kinematics, body cavity derivation, and coupled power solver."""

from __future__ import annotations

import math

from pydantic import BaseModel, Field

from yuanmeng_mcp.catalog.loader import CatalogRepository
from yuanmeng_mcp.models.catalog import ActuatorSpec, BatterySpec
from yuanmeng_mcp.models.project import DiagnosticItem, RobotSpecInput
from yuanmeng_mcp.solvers.power import (
    PowerBudgetSummary,
    PowerRailInput,
    compute_power_budget,
    lookup_by_voltage,
    validate_power_tree,
)

_LEG_SPECS: tuple[tuple[str, float, float], ...] = (
    ("fl", 1.0, 1.0),
    ("fr", 1.0, -1.0),
    ("rl", -1.0, 1.0),
    ("rr", -1.0, -1.0),
)

_DEFAULT_HIP_LIMIT_DEG: tuple[float, float] = (-80.0, 80.0)
_DEFAULT_KNEE_LIMIT_DEG: tuple[float, float] = (-120.0, 120.0)
_DEFAULT_RAIL_VOLTAGE_V = 5.0
_TRANSITION_STEP_DEG = 5.0

_DEFAULT_TRANSITION_PAIRS: list[tuple[str, str]] = [
    ("stand", "max_forward"),
    ("max_forward", "max_backward"),
    ("max_backward", "crouch"),
    ("crouch", "stand"),
]

_DEFAULT_LEG_POSE_ANGLES: dict[str, tuple[float, float]] = {
    "stand": (25.0, -50.0),
    "max_forward": (55.0, -10.0),
    "max_backward": (-55.0, 10.0),
    "crouch": (45.0, -90.0),
}


class KinematicsInput(BaseModel):
    """Input geometry, actuator, battery, and optional poses for 8-DOF quadruped solve."""

    spec: RobotSpecInput
    actuator_id: str
    battery_id: str
    hip_spacing_x_mm: float = Field(gt=0, allow_inf_nan=False)
    hip_spacing_y_mm: float = Field(gt=0, allow_inf_nan=False)
    thigh_length_mm: float = Field(gt=0, allow_inf_nan=False)
    shin_length_mm: float = Field(gt=0, allow_inf_nan=False)
    joint_limits_deg: dict[str, tuple[float, float]] | None = None
    poses_deg: dict[str, dict[str, float]] | None = None


class JointSpec(BaseModel):
    """Revolute joint definition in ROS right-handed URDF coordinates."""

    name: str
    parent: str
    child: str
    origin_xyz_mm: tuple[float, float, float]
    axis: tuple[float, float, float]
    limit_deg: tuple[float, float]


class BodyEnvelope(BaseModel):
    """Derived chassis outer envelope and internal PCB cavity bounds."""

    outer_length_mm: float
    outer_width_mm: float
    min_height_mm: float
    pcb_cavity_max_mm: tuple[float, float]


class KinematicsPowerResult(BaseModel):
    """Complete kinematics, cavity envelope, torque, and power validation output."""

    actuator_id: str
    battery_id: str
    joint_tree: list[JointSpec]
    poses_deg: dict[str, dict[str, float]]
    transition_pairs: list[tuple[str, str]]
    body_envelope: BodyEnvelope
    estimated_mass_g: float
    max_lever_arm_mm: float
    required_torque_kg_cm: float
    actuator_torque_kg_cm: float
    com_xy_mm: tuple[float, float]
    power_budget: PowerBudgetSummary
    errors: list[DiagnosticItem]
    warnings: list[DiagnosticItem]


def _default_poses() -> dict[str, dict[str, float]]:
    poses: dict[str, dict[str, float]] = {}
    for pose_name, (hip_deg, knee_deg) in _DEFAULT_LEG_POSE_ANGLES.items():
        pose: dict[str, float] = {}
        for leg, _, _ in _LEG_SPECS:
            pose[f"{leg}_hip_joint"] = hip_deg
            pose[f"{leg}_knee_joint"] = knee_deg
        poses[pose_name] = pose
    return poses


def _resolve_poses(inp: KinematicsInput) -> dict[str, dict[str, float]]:
    resolved = _default_poses()
    if inp.poses_deg is None:
        return resolved
    for pose_name, angles in inp.poses_deg.items():
        base = dict(resolved.get(pose_name, resolved["stand"]))
        base.update(angles)
        resolved[pose_name] = base
    return resolved


def _build_joint_tree(
    inp: KinematicsInput,
    limits_override: dict[str, tuple[float, float]] | None,
) -> list[JointSpec]:
    hx = inp.hip_spacing_x_mm / 2.0
    hy = inp.hip_spacing_y_mm / 2.0
    joints: list[JointSpec] = []
    for leg, sx, sy in _LEG_SPECS:
        hip_name = f"{leg}_hip_joint"
        knee_name = f"{leg}_knee_joint"
        hip_limit = (
            limits_override.get(hip_name, _DEFAULT_HIP_LIMIT_DEG)
            if limits_override
            else _DEFAULT_HIP_LIMIT_DEG
        )
        knee_limit = (
            limits_override.get(knee_name, _DEFAULT_KNEE_LIMIT_DEG)
            if limits_override
            else _DEFAULT_KNEE_LIMIT_DEG
        )
        joints.append(
            JointSpec(
                name=hip_name,
                parent="base_link",
                child=f"{leg}_thigh_link",
                origin_xyz_mm=(sx * hx, sy * hy, 0.0),
                axis=(0.0, 1.0, 0.0),
                limit_deg=hip_limit,
            )
        )
        joints.append(
            JointSpec(
                name=knee_name,
                parent=f"{leg}_thigh_link",
                child=f"{leg}_shin_link",
                origin_xyz_mm=(0.0, 0.0, -inp.thigh_length_mm),
                axis=(0.0, 1.0, 0.0),
                limit_deg=knee_limit,
            )
        )
    return joints


def _derive_body_envelope(
    inp: KinematicsInput,
    actuator: ActuatorSpec,
    battery: BatterySpec,
) -> tuple[BodyEnvelope, list[DiagnosticItem]]:
    errors: list[DiagnosticItem] = []
    outer_length_mm = max(
        inp.spec.target_length_mm,
        inp.hip_spacing_x_mm + actuator.body_dims_mm[0] + 10.0,
    )
    outer_width_mm = max(
        inp.spec.target_width_mm,
        inp.hip_spacing_y_mm + actuator.body_dims_mm[1] + 6.0,
    )

    wall_mm = 2.0
    clearance_mm = 2.0
    # Leave shell wall + servo ear/pocket & connector overhang margin along X and Y.
    pcb_cavity_x = outer_length_mm - 2.0 * (wall_mm + clearance_mm) - 12.0
    pcb_cavity_y = max(
        32.0,
        inp.hip_spacing_y_mm - actuator.body_dims_mm[1] - 2.0 * clearance_mm,
    )

    min_height_mm = max(
        actuator.body_dims_mm[2] + 2.0 * wall_mm + 2.0,
        battery.dims_mm[2] + 12.0 + 2.0 * wall_mm,
    )

    if (
        pcb_cavity_x <= 0.0
        or pcb_cavity_y <= 0.0
        or pcb_cavity_x >= outer_length_mm
        or pcb_cavity_y >= outer_width_mm
    ):
        errors.append(
            DiagnosticItem(
                code="BODY_ENVELOPE_INSUFFICIENT",
                severity="error",
                field="body_envelope",
                message=(
                    f"Derived PCB cavity ({pcb_cavity_x:.1f} x {pcb_cavity_y:.1f} mm) is invalid "
                    f"for outer envelope ({outer_length_mm:.1f} x {outer_width_mm:.1f} mm)."
                ),
                suggestion="Increase target_length_mm/target_width_mm or hip spacing.",
            )
        )

    if (
        battery.dims_mm[0] > outer_length_mm - 8.0
        or battery.dims_mm[1] > outer_width_mm - 8.0
    ):
        errors.append(
            DiagnosticItem(
                code="BATTERY_ENVELOPE_TOO_LARGE",
                severity="error",
                field="battery_id",
                message=(
                    f"Battery {battery.id!r} footprint ({battery.dims_mm[0]:.1f} x {battery.dims_mm[1]:.1f} mm) "
                    f"exceeds usable body cavity ({outer_length_mm - 8.0:.1f} x {outer_width_mm - 8.0:.1f} mm)."
                ),
                suggestion="Increase body dimensions/hip spacing or choose a smaller battery pack.",
            )
        )

    envelope = BodyEnvelope(
        outer_length_mm=outer_length_mm,
        outer_width_mm=outer_width_mm,
        min_height_mm=min_height_mm,
        pcb_cavity_max_mm=(pcb_cavity_x, pcb_cavity_y),
    )
    return envelope, errors


def _leg_foot_x_and_lever(
    thigh_mm: float,
    shin_mm: float,
    theta_h_deg: float,
    theta_k_deg: float,
) -> tuple[float, float]:
    theta_h = math.radians(theta_h_deg)
    theta_total = math.radians(theta_h_deg + theta_k_deg)
    x_knee = thigh_mm * math.sin(theta_h)
    x_foot = x_knee + shin_mm * math.sin(theta_total)
    lever = max(abs(x_foot), abs(x_foot - x_knee))
    return x_foot, lever


def _pose_max_lever(
    pose: dict[str, float],
    thigh_mm: float,
    shin_mm: float,
) -> float:
    return max(
        _leg_foot_x_and_lever(
            thigh_mm,
            shin_mm,
            pose[f"{leg}_hip_joint"],
            pose[f"{leg}_knee_joint"],
        )[1]
        for leg, _, _ in _LEG_SPECS
    )


def _sweep_max_lever_arm(
    poses: dict[str, dict[str, float]],
    transition_pairs: list[tuple[str, str]],
    thigh_mm: float,
    shin_mm: float,
) -> float:
    max_lever = max(
        _pose_max_lever(pose, thigh_mm, shin_mm) for pose in poses.values()
    )
    joint_names = [
        f"{leg}_{kind}_joint"
        for leg, _, _ in _LEG_SPECS
        for kind in ("hip", "knee")
    ]
    for src_name, dst_name in transition_pairs:
        src = poses[src_name]
        dst = poses[dst_name]
        max_delta = max(abs(dst[j] - src[j]) for j in joint_names)
        n_steps = max(1, math.ceil(max_delta / _TRANSITION_STEP_DEG))
        for step in range(n_steps + 1):
            alpha = step / n_steps
            frame = {
                j: src[j] + alpha * (dst[j] - src[j])
                for j in joint_names
            }
            max_lever = max(max_lever, _pose_max_lever(frame, thigh_mm, shin_mm))
    return max_lever


def _cross(o: tuple[float, float], a: tuple[float, float], b: tuple[float, float]) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _convex_hull(points: list[tuple[float, float]]) -> list[tuple[float, float]]:
    pts = sorted(set(points))
    if len(pts) <= 2:
        return pts
    lower: list[tuple[float, float]] = []
    for p in pts:
        while len(lower) >= 2 and _cross(lower[-2], lower[-1], p) <= 0.0:
            lower.pop()
        lower.append(p)
    upper: list[tuple[float, float]] = []
    for p in reversed(pts):
        while len(upper) >= 2 and _cross(upper[-2], upper[-1], p) <= 0.0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def _point_in_support_polygon(
    pt: tuple[float, float],
    feet_xy: list[tuple[float, float]],
    tol: float = 1e-6,
) -> bool:
    hull = _convex_hull(feet_xy)
    if len(hull) < 3:
        if len(hull) == 2:
            a, b = hull
            if abs(_cross(a, b, pt)) > tol:
                return False
            return (
                min(a[0], b[0]) - tol <= pt[0] <= max(a[0], b[0]) + tol
                and min(a[1], b[1]) - tol <= pt[1] <= max(a[1], b[1]) + tol
            )
        if len(hull) == 1:
            return math.hypot(pt[0] - hull[0][0], pt[1] - hull[0][1]) <= tol
        return False

    for idx in range(len(hull)):
        a = hull[idx]
        b = hull[(idx + 1) % len(hull)]
        if _cross(a, b, pt) < -tol:
            return False
    return True


def _build_power_inputs(
    catalog: CatalogRepository,
) -> tuple[list[PowerRailInput], dict[str, list[str]]]:
    buck_servo = catalog.get_block("buck_servo_dual_5v")
    buck_logic = catalog.get_block("buck_logic_3v3")
    sr = buck_servo.electrical_ratings
    lr = buck_logic.electrical_ratings

    try:
        mcu_block = catalog.get_block("mcu_esp32s3_wroom_core")
        logic_peak_a = mcu_block.electrical_ratings.get("i_peak_a", 0.5)
    except KeyError:
        logic_peak_a = 0.5

    rails = [
        PowerRailInput(
            net="+5V_SERVO_L",
            v_out=sr["v_out_v"],
            i_cont_a=sr["i_cont_a"],
            i_ocp_min_a=sr["ocp_min_a"],
            duty_max=sr["duty_max"],
            efficiency=sr["efficiency"],
            servo_count=4,
        ),
        PowerRailInput(
            net="+5V_SERVO_R",
            v_out=sr["v_out_v"],
            i_cont_a=sr["i_cont_a"],
            i_ocp_min_a=sr["ocp_min_a"],
            duty_max=sr["duty_max"],
            efficiency=sr["efficiency"],
            servo_count=4,
        ),
        PowerRailInput(
            net="+3V3",
            v_out=lr["v_out_v"],
            i_cont_a=lr["i_cont_a"],
            i_ocp_min_a=lr["ocp_min_a"],
            duty_max=lr["duty_max"],
            efficiency=lr["efficiency"],
            servo_count=0,
            i_logic_peak_a=logic_peak_a,
        ),
    ]

    rail_loads: dict[str, list[str]] = {
        "+5V_SERVO_L": ["U_BUCK_L"],
        "+5V_SERVO_R": ["U_BUCK_R"],
    }
    for net in buck_servo.internal_nets:
        if net.name in rail_loads:
            rail_loads[net.name].extend(pin.split(".", 1)[0] for pin in net.pins)
    try:
        servo_drv = catalog.get_block("servo_pca9685_8ch_split")
        for net in servo_drv.internal_nets:
            if net.name in rail_loads:
                rail_loads[net.name].extend(pin.split(".", 1)[0] for pin in net.pins)
    except KeyError:
        pass

    return rails, rail_loads


def solve_kinematics_and_power(
    inp: KinematicsInput,
    catalog: CatalogRepository,
) -> KinematicsPowerResult:
    """Solve 8-DOF kinematics, body cavity, torque margin, and 5-rule power validation."""
    actuator = catalog.get_actuator(inp.actuator_id)
    battery = catalog.get_battery(inp.battery_id)

    errors: list[DiagnosticItem] = []
    warnings: list[DiagnosticItem] = []

    joint_tree = _build_joint_tree(inp, inp.joint_limits_deg)
    limits_by_joint = {j.name: j.limit_deg for j in joint_tree}
    poses = _resolve_poses(inp)
    transition_pairs = list(_DEFAULT_TRANSITION_PAIRS)

    # Check joint limits across all poses
    for pose_name, pose in poses.items():
        for joint_name, angle_deg in pose.items():
            if joint_name not in limits_by_joint:
                errors.append(
                    DiagnosticItem(
                        code="UNKNOWN_JOINT",
                        severity="error",
                        field=f"poses_deg.{pose_name}.{joint_name}",
                        message=f"Unknown joint {joint_name!r} in pose {pose_name!r}.",
                        suggestion="Use one of the 8 standard joint names (fl/fr/rl/rr _hip_joint/_knee_joint).",
                    )
                )
                continue
            low, high = limits_by_joint[joint_name]
            if angle_deg < low or angle_deg > high:
                errors.append(
                    DiagnosticItem(
                        code="JOINT_LIMIT_EXCEEDED",
                        severity="error",
                        field=f"poses_deg.{pose_name}.{joint_name}",
                        message=(
                            f"Joint {joint_name} angle {angle_deg:.1f} deg in pose {pose_name!r} "
                            f"exceeds limit [{low:.1f}, {high:.1f}] deg."
                        ),
                        suggestion="Clamp pose angles within servo mechanical travel limits.",
                    )
                )

    # Derive body envelope and cavity bounds
    body_envelope, env_errors = _derive_body_envelope(inp, actuator, battery)
    errors.extend(env_errors)

    # Mass budget (8 servos + battery + electronics + chassis + 4 leg pairs)
    estimated_mass_g = (
        8.0 * actuator.mass_g
        + battery.mass_g
        + 28.0
        + 65.0
        + 4.0 * (0.18 * (inp.thigh_length_mm + inp.shin_length_mm))
    )

    # Swept FK lever arm across preset poses and 5-deg transition frames
    max_lever_arm_mm = _sweep_max_lever_arm(
        poses, transition_pairs, inp.thigh_length_mm, inp.shin_length_mm
    )
    required_torque_kg_cm = (
        (estimated_mass_g / 1000.0 / 2.0) * (max_lever_arm_mm / 10.0) * 1.5
    )
    actuator_torque_kg_cm = lookup_by_voltage(
        actuator.torque_kg_cm_by_v, _DEFAULT_RAIL_VOLTAGE_V
    )

    if actuator_torque_kg_cm < required_torque_kg_cm:
        errors.append(
            DiagnosticItem(
                code="TORQUE_INSUFFICIENT",
                severity="error",
                field="actuator_id",
                message=(
                    f"Actuator {actuator.id!r} torque {actuator_torque_kg_cm:.2f} kg·cm is below "
                    f"required {required_torque_kg_cm:.2f} kg·cm (mass {estimated_mass_g:.1f} g, "
                    f"max lever arm {max_lever_arm_mm:.1f} mm)."
                ),
                suggestion="Shorten thigh/shin leg links or upgrade actuator to 'mg92b'.",
            )
        )

    # Static CoM inside stand support polygon check
    com_xy_mm = (0.0, 0.0)
    hx = inp.hip_spacing_x_mm / 2.0
    hy = inp.hip_spacing_y_mm / 2.0
    stand_pose = poses["stand"]
    stand_feet_xy = [
        (
            sx * hx
            + _leg_foot_x_and_lever(
                inp.thigh_length_mm,
                inp.shin_length_mm,
                stand_pose[f"{leg}_hip_joint"],
                stand_pose[f"{leg}_knee_joint"],
            )[0],
            sy * hy,
        )
        for leg, sx, sy in _LEG_SPECS
    ]
    if not _point_in_support_polygon(com_xy_mm, stand_feet_xy):
        errors.append(
            DiagnosticItem(
                code="COM_OUTSIDE_SUPPORT",
                severity="error",
                field="poses_deg.stand",
                message="Static CoM (0.0, 0.0) lies outside the 4-foot support polygon in 'stand' pose.",
                suggestion="Adjust stand pose hip/knee angles so front and rear feet straddle CoM.",
            )
        )

    # Power budget & 5-rule validation
    rails, rail_loads = _build_power_inputs(catalog)
    power_budget = compute_power_budget(
        rails, battery, actuator, rail_voltage_v=_DEFAULT_RAIL_VOLTAGE_V
    )
    power_errors = validate_power_tree(
        rails, [], rail_loads, battery, actuator, rail_voltage_v=_DEFAULT_RAIL_VOLTAGE_V
    )
    errors.extend(power_errors)

    return KinematicsPowerResult(
        actuator_id=inp.actuator_id,
        battery_id=inp.battery_id,
        joint_tree=joint_tree,
        poses_deg=poses,
        transition_pairs=transition_pairs,
        body_envelope=body_envelope,
        estimated_mass_g=estimated_mass_g,
        max_lever_arm_mm=max_lever_arm_mm,
        required_torque_kg_cm=required_torque_kg_cm,
        actuator_torque_kg_cm=actuator_torque_kg_cm,
        com_xy_mm=com_xy_mm,
        power_budget=power_budget,
        errors=errors,
        warnings=warnings,
    )
