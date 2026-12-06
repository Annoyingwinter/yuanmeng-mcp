"""5-rule power tree validator and power budget solver."""

from __future__ import annotations

import re

from pydantic import BaseModel, Field

from yuanmeng_mcp.models.catalog import ActuatorSpec, BatterySpec
from yuanmeng_mcp.models.project import DiagnosticItem

_DEFAULT_LOGIC_V = 3.3
_DEFAULT_LOGIC_PEAK_A = 0.5
_DEFAULT_BUCK_EFFICIENCY = 0.85

_FORBIDDEN_SERVO_RAIL_TOKENS: tuple[str, ...] = (
    "ESP32",
    "OV2640",
    "CAM",
    "MAX98357",
    "AUDIO",
    "MPU",
    "ICM",
    "IMU",
    "PCA",
    "MCU",
)

_ALLOWED_SERVO_RAIL_PATTERNS: tuple[re.Pattern[str], ...] = (
    re.compile(r"^U_BUCK(?:\d|_|$)"),
    # Passive/feedback resistors (e.g. buck_servo_dual_5v R_FB_TOP_L/R and
    # Task 4 global expanded R1..Rn) are allowed on +5V_SERVO*, whereas all
    # non-buck ICs (U_*) and MCU/camera/audio/IMU loads remain forbidden.
    re.compile(r"^R(?:\d|_|$)"),
    re.compile(r"^C(?:\d|_|$)"),
    re.compile(r"^L(?:\d|_|$)"),
    re.compile(r"^(?:FB|F)(?:\d|_|$)"),
    re.compile(r"^TP(?:\d|_|$)"),
    re.compile(r"^J_S(?:RV|ERVO)(?:\d|_|$)"),
)


class PowerRailInput(BaseModel):
    """Electrical rating and load summary for a single regulated power rail."""

    net: str
    v_out: float = Field(gt=0, allow_inf_nan=False)
    i_cont_a: float = Field(gt=0, allow_inf_nan=False)
    i_ocp_min_a: float = Field(gt=0, allow_inf_nan=False)
    duty_max: float = Field(gt=0, le=1.0, allow_inf_nan=False)
    efficiency: float = Field(default=0.85, gt=0, le=1.0, allow_inf_nan=False)
    servo_count: int = Field(default=0, ge=0)
    i_logic_peak_a: float = Field(default=0.0, ge=0, allow_inf_nan=False)


class LdoCheckInput(BaseModel):
    """Linear regulator thermal dissipation check input."""

    refdes: str
    v_in_max: float = Field(gt=0, allow_inf_nan=False)
    v_out: float = Field(gt=0, allow_inf_nan=False)
    i_load_a: float = Field(ge=0, allow_inf_nan=False)


class PowerBudgetSummary(BaseModel):
    """Computed rail and battery peak-current power budget."""

    rail_voltage_v: float
    servo_run_total_a: float
    servo_stall_total_a: float
    logic_peak_a: float
    i_bat_peak_total_a: float
    battery_max_discharge_a: float


def lookup_by_voltage(table: dict[str, float], voltage_v: float) -> float:
    """Look up or linearly interpolate a voltage-keyed parameter, clamped to range."""
    if not table:
        raise ValueError("Voltage lookup table is empty")
    points = sorted((float(k), float(v)) for k, v in table.items())
    for k_v, val in points:
        if abs(k_v - voltage_v) <= 1e-6:
            return val
    if voltage_v <= points[0][0]:
        return points[0][1]
    if voltage_v >= points[-1][0]:
        return points[-1][1]
    for (v0, y0), (v1, y1) in zip(points, points[1:]):
        if v0 <= voltage_v <= v1:
            frac = (voltage_v - v0) / (v1 - v0)
            return y0 + frac * (y1 - y0)
    return points[-1][1]


def _lookup_stall_a(actuator: ActuatorSpec, rail_voltage_v: float) -> float:
    return lookup_by_voltage(actuator.stall_ma_by_v, rail_voltage_v) / 1000.0


def _compute_logic_peak_and_bat_a(
    rails: list[PowerRailInput],
    v_bat_min: float,
) -> tuple[float, float]:
    logic_rails = [r for r in rails if r.servo_count == 0]
    if logic_rails:
        logic_peak_a = sum(r.i_logic_peak_a for r in logic_rails)
        logic_bat_a = (
            sum((r.v_out * r.i_logic_peak_a) / r.efficiency for r in logic_rails)
            / v_bat_min
        )
        return logic_peak_a, logic_bat_a

    # Conservative default logic draw (3.3V * 0.5A = 1.65W) when no logic rail is supplied.
    default_logic_w = _DEFAULT_LOGIC_V * _DEFAULT_LOGIC_PEAK_A
    logic_bat_a = (default_logic_w / _DEFAULT_BUCK_EFFICIENCY) / v_bat_min
    return _DEFAULT_LOGIC_PEAK_A, logic_bat_a


def compute_power_budget(
    rails: list[PowerRailInput],
    battery: BatterySpec,
    actuator: ActuatorSpec,
    rail_voltage_v: float = 5.0,
) -> PowerBudgetSummary:
    """Compute servo, logic, and Buck-converted battery peak discharge budget."""
    i_run_each = actuator.run_ma / 1000.0
    i_stall_each = _lookup_stall_a(actuator, rail_voltage_v)

    servo_rails = [r for r in rails if r.servo_count > 0]
    servo_run_total_a = sum(r.servo_count * i_run_each for r in servo_rails)
    servo_stall_total_a = sum(r.servo_count * i_stall_each for r in servo_rails)

    servo_bat_a = (
        sum((r.v_out * r.servo_count * i_stall_each) / r.efficiency for r in servo_rails)
        / battery.v_min
    )
    logic_peak_a, logic_bat_a = _compute_logic_peak_and_bat_a(rails, battery.v_min)

    return PowerBudgetSummary(
        rail_voltage_v=rail_voltage_v,
        servo_run_total_a=servo_run_total_a,
        servo_stall_total_a=servo_stall_total_a,
        logic_peak_a=logic_peak_a,
        i_bat_peak_total_a=servo_bat_a + logic_bat_a,
        battery_max_discharge_a=battery.capacity_ah * battery.c_rate,
    )


def _is_allowed_servo_rail_load(refdes: str) -> bool:
    token = refdes.strip().upper()
    if not token:
        return False
    if any(bad in token for bad in _FORBIDDEN_SERVO_RAIL_TOKENS):
        return False
    return any(pattern.match(token) for pattern in _ALLOWED_SERVO_RAIL_PATTERNS)


def validate_power_tree(
    rails: list[PowerRailInput],
    ldos: list[LdoCheckInput],
    rail_loads: dict[str, list[str]],
    battery: BatterySpec,
    actuator: ActuatorSpec,
    rail_voltage_v: float = 5.0,
) -> list[DiagnosticItem]:
    """Validate power rails, LDO thermal margin, dirty-rail isolation, and battery discharge."""
    diagnostics: list[DiagnosticItem] = []
    i_run_each = actuator.run_ma / 1000.0
    i_stall_each = _lookup_stall_a(actuator, rail_voltage_v)

    for rail in rails:
        # Rule 1: Continuous & OCP current check for servo rails
        if rail.servo_count > 0:
            i_run_sum = rail.servo_count * i_run_each
            if rail.i_cont_a < 1.25 * i_run_sum:
                diagnostics.append(
                    DiagnosticItem(
                        code="BUCK_CONT_CURRENT_INSUFFICIENT",
                        severity="error",
                        field=f"rails.{rail.net}.i_cont_a",
                        message=(
                            f"Rail {rail.net} continuous rating {rail.i_cont_a:.2f} A is below "
                            f"1.25x servo run sum ({1.25 * i_run_sum:.2f} A)."
                        ),
                        suggestion="Select a higher-current buck converter or reduce servos per rail.",
                    )
                )

            i_stall_rail = rail.servo_count * i_stall_each
            if rail.i_ocp_min_a <= i_stall_rail:
                diagnostics.append(
                    DiagnosticItem(
                        code="BUCK_OCP_BELOW_STALL",
                        severity="error",
                        field=f"rails.{rail.net}.i_ocp_min_a",
                        message=(
                            f"Rail {rail.net} minimum OCP threshold {rail.i_ocp_min_a:.2f} A is not "
                            f"above simultaneous stall current {i_stall_rail:.2f} A."
                        ),
                        suggestion="Increase buck OCP rating or split servos across additional rails.",
                    )
                )

        # Rule 2: Low-battery dropout check
        if battery.v_min * rail.duty_max < rail.v_out + 0.3:
            diagnostics.append(
                DiagnosticItem(
                    code="BUCK_DROPOUT_MARGIN",
                    severity="error",
                    field=f"rails.{rail.net}.duty_max",
                    message=(
                        f"Rail {rail.net} max output at V_min ({battery.v_min * rail.duty_max:.2f} V) "
                        f"falls below v_out + 0.3V ({rail.v_out + 0.3:.2f} V)."
                    ),
                    suggestion="Use a buck regulator with higher max duty cycle or higher battery v_min.",
                )
            )

    # Rule 3: LDO thermal dissipation cap (> 0.5 W fails)
    for ldo in ldos:
        p_diss = (ldo.v_in_max - ldo.v_out) * ldo.i_load_a
        if p_diss > 0.5:
            diagnostics.append(
                DiagnosticItem(
                    code="LDO_THERMAL_EXCEEDED",
                    severity="error",
                    field=f"ldos.{ldo.refdes}",
                    message=(
                        f"LDO {ldo.refdes} worst-case dissipation {p_diss:.2f} W exceeds 0.50 W limit."
                    ),
                    suggestion="Replace linear LDO with a synchronous buck regulator (e.g., buck_logic_3v3).",
                )
            )

    # Rule 4: Dirty servo rail isolation
    for net_name, attached_refs in rail_loads.items():
        if not net_name.strip().upper().startswith("+5V_SERVO"):
            continue
        for refdes in attached_refs:
            if not _is_allowed_servo_rail_load(refdes):
                diagnostics.append(
                    DiagnosticItem(
                        code="DIRTY_SERVO_RAIL_VIOLATION",
                        severity="error",
                        field=f"rail_loads.{net_name}",
                        message=(
                            f"Logic/sensitive component {refdes!r} attached to dirty servo rail {net_name!r}."
                        ),
                        suggestion="Move logic/sensor/MCU/camera/audio loads onto clean +3V3 rail.",
                    )
                )

    # Rule 5: Battery discharge capability (power-converted via buck efficiency at V_min)
    summary = compute_power_budget(rails, battery, actuator, rail_voltage_v=rail_voltage_v)
    if summary.battery_max_discharge_a < 1.3 * summary.i_bat_peak_total_a:
        diagnostics.append(
            DiagnosticItem(
                code="BATTERY_DISCHARGE_INSUFFICIENT",
                severity="error",
                field="battery",
                message=(
                    f"Battery max discharge {summary.battery_max_discharge_a:.2f} A is below "
                    f"1.3x peak converted load ({1.3 * summary.i_bat_peak_total_a:.2f} A)."
                ),
                suggestion="Select a battery pack with higher capacity (Ah) or C-rate.",
            )
        )

    return diagnostics
