"""Deterministic Electrical Rule Check (ERC) solver for expanded circuits."""

from __future__ import annotations

import re
from collections import defaultdict
from typing import Any

from pydantic import BaseModel, Field

from yuanmeng_mcp.models.catalog import ActuatorSpec, BatterySpec, McuPinTable, SymbolKind
from yuanmeng_mcp.models.project import DiagnosticItem
from yuanmeng_mcp.solvers.power import LdoCheckInput, PowerRailInput, validate_power_tree

_DOMAIN_ALIASES: dict[str, str] = {
    "GND": "GND",
    "3V3": "+3V3",
    "+3V3": "+3V3",
    "VBAT": "VBAT",
    "VIN_LOGIC": "VIN_LOGIC",
    "VBUS_5V": "VBUS_USB",
    "VBUS_USB": "VBUS_USB",
    "+5V_SERVO_L": "+5V_SERVO_L",
    "+5V_SERVO_R": "+5V_SERVO_R",
    "VREG5": "VREG5",
}

_GND_PIN_NAMES: frozenset[str] = frozenset(
    {"GND", "VSS", "EPAD", "BAT-", "AGND", "PGND", "DGND"}
)

_EXPLICIT_POWER_PIN_TOKENS: frozenset[str] = frozenset(
    {
        "3V3",
        "+3V3",
        "VBAT",
        "BAT+",
        "VBUS",
        "VBUS_1",
        "VBUS_2",
        "VBUS_USB",
        "VIN_LOGIC",
        "+5V_SERVO_L",
        "+5V_SERVO_R",
    }
)

_SENSITIVE_CATEGORIES: tuple[str, ...] = ("mcu", "audio", "camera", "imu")


class ExpandedComponent(BaseModel):
    """Expanded board-level component instance with deterministic global RefDes."""

    refdes: str
    block_id: str
    local_ref: str
    component_id: str
    category: str
    symbol_kind: SymbolKind
    value: str
    package: str
    role: str
    procurement_ref: str
    datasheet_url: str
    datasheet_page: str
    datasheet_verified: bool


class NetSpec(BaseModel):
    """Expanded board-level net connecting global `<refdes>.<pin>` endpoints."""

    name: str
    pins: list[str]
    power_domain: str | None = None


class PinConnectionRow(BaseModel):
    """Per-pin connectivity and guardrail audit row."""

    refdes: str
    component_id: str
    pin_num: str
    pin_name: str
    net_name: str
    electrical_type: str
    guard_status: str


class SignalBinding(BaseModel):
    """Logical external signal port binding to an MCU GPIO."""

    port_key: str
    block_id: str
    port_name: str
    mcu_gpio: str
    required_capability: str | None = None
    i2c_address_7bit: str | None = None


class ExpandedCircuit(BaseModel):
    """Complete expanded circuit representation evaluated by ERC and exporters."""

    block_ids: list[str]
    components: list[ExpandedComponent]
    nets: list[NetSpec]
    pin_rows: list[PinConnectionRow]
    signal_bindings: list[SignalBinding]
    rails: list[PowerRailInput]
    ldo_checks: list[LdoCheckInput] = Field(default_factory=list)
    verification_statuses: dict[str, str]


def _coerce_models(items: list[Any], model_cls: type[Any]) -> list[Any]:
    return [item if isinstance(item, model_cls) else model_cls.model_validate(item) for item in items]


def _split_pin_ref(pin_ref: str) -> tuple[str, str]:
    if "." not in pin_ref:
        return pin_ref.strip(), ""
    refdes, pin_tok = pin_ref.split(".", 1)
    return refdes.strip(), pin_tok.strip()


def _normalize_domain(name: str | None) -> str | None:
    if name is None:
        return None
    return _DOMAIN_ALIASES.get(name.strip().upper())


def _is_3v3_rail_net(net: NetSpec) -> bool:
    return net.name.strip().upper() in {"+3V3", "3V3"}


def _infer_pin_power_domain(
    comp: ExpandedComponent | None,
    row: PinConnectionRow | None,
    pin_tok: str,
) -> tuple[bool, str | None, bool]:
    """Return ``(is_gnd, canonical_power_domain, is_non_gnd_power_pin)`` for one pin ref."""
    pin_names_upper = {pin_tok.strip().upper()}
    if row is not None:
        pin_names_upper.add(row.pin_name.strip().upper())

    is_gnd = (row is not None and row.electrical_type == "gnd") or bool(
        pin_names_upper & _GND_PIN_NAMES
    )

    is_power_etype = row is None or row.electrical_type in {"power_in", "power_out"}
    if not is_power_etype and not (pin_names_upper & _EXPLICIT_POWER_PIN_TOKENS):
        return is_gnd, None, False

    if pin_names_upper & {"3V3", "+3V3"}:
        return is_gnd, "+3V3", True
    if pin_names_upper & {"VBUS", "VBUS_1", "VBUS_2", "VBUS_USB"}:
        return is_gnd, "VBUS_USB", True
    if pin_names_upper & {"VBAT", "BAT+"}:
        return is_gnd, "VBAT", True
    if "VIN_LOGIC" in pin_names_upper:
        return is_gnd, "VIN_LOGIC", True
    if "+5V_SERVO_L" in pin_names_upper:
        return is_gnd, "+5V_SERVO_L", True
    if "+5V_SERVO_R" in pin_names_upper:
        return is_gnd, "+5V_SERVO_R", True

    if is_power_etype:
        if "VDD" in pin_names_upper:
            if comp is not None and comp.component_id == "nxp_pca9685pw":
                return is_gnd, "+3V3", True
            return is_gnd, None, True
        if "VCC" in pin_names_upper:
            if comp is not None and comp.category == "connector_servo":
                upper_local = comp.local_ref.upper()
                if "_L" in upper_local:
                    return is_gnd, "+5V_SERVO_L", True
                if "_R" in upper_local:
                    return is_gnd, "+5V_SERVO_R", True
            return is_gnd, None, True
        if "VIN" in pin_names_upper and comp is not None:
            if comp.component_id == "ti_tps56628dda":
                return is_gnd, "VBAT", True
            if comp.component_id == "ti_tps562201ddcr":
                return is_gnd, "VIN_LOGIC", True
            return is_gnd, None, True
        if "VREG" in pin_names_upper and comp is not None and comp.component_id == "ti_tps56628dda":
            return is_gnd, "VREG5", True
        if row is not None and row.electrical_type in {"power_in", "power_out"}:
            return is_gnd, None, True

    return is_gnd, None, False


def _extract_name_rail_domains(net_name: str) -> set[str]:
    """Detect canonical power/GND rail tokens from exact or composite rail names."""
    upper = net_name.strip().upper()
    if upper in _DOMAIN_ALIASES:
        return {_DOMAIN_ALIASES[upper]}
    parts = [
        part
        for part in re.split(
            r"[/,\s|]+|_(?=(?:\+3V3|\+5V_SERVO_L|\+5V_SERVO_R|GND|VBAT|VIN_LOGIC|VBUS_USB|VBUS_5V)(?:$|[/,\s|_]))",
            upper,
        )
        if part
    ]
    return {_DOMAIN_ALIASES[part] for part in parts if part in _DOMAIN_ALIASES}


def _check_power_and_gnd_shorts(
    nets: list[NetSpec],
    comp_by_ref: dict[str, ExpandedComponent],
    pin_row_index: dict[tuple[str, str], PinConnectionRow],
) -> list[DiagnosticItem]:
    diagnostics: list[DiagnosticItem] = []
    for net in nets:
        has_gnd = False
        has_non_gnd_power = False
        domains: set[str] = set()

        name_domains = _extract_name_rail_domains(net.name)
        for nd in name_domains:
            if nd == "GND":
                has_gnd = True
            else:
                domains.add(nd)

        pd = _normalize_domain(net.power_domain)
        if pd == "GND":
            has_gnd = True
        elif pd is not None:
            domains.add(pd)

        for pin_ref in net.pins:
            refdes, pin_tok = _split_pin_ref(pin_ref)
            row = pin_row_index.get((refdes, pin_tok))
            comp = comp_by_ref.get(refdes)
            pin_gnd, pin_domain, pin_power = _infer_pin_power_domain(comp, row, pin_tok)
            if pin_gnd:
                has_gnd = True
            if pin_power:
                has_non_gnd_power = True
            if pin_domain is not None:
                domains.add(pin_domain)

        if has_gnd and (domains or has_non_gnd_power):
            diagnostics.append(
                DiagnosticItem(
                    code="POWER_SHORT",
                    severity="error",
                    field=f"nets.{net.name}",
                    message=(
                        f"Net {net.name!r} shorts GND with non-GND power rail/pins "
                        f"({sorted(domains) or ['power_pin']})."
                    ),
                    suggestion="Separate GND return from positive power rails.",
                )
            )
        elif len(domains) > 1:
            diagnostics.append(
                DiagnosticItem(
                    code="POWER_SHORT",
                    severity="error",
                    field=f"nets.{net.name}",
                    message=(
                        f"Net {net.name!r} merges distinct power domains: {sorted(domains)}."
                    ),
                    suggestion="Keep distinct voltage/power domains isolated on separate nets.",
                )
            )
    return diagnostics


def _check_mcu_pin_guardrails(
    signal_bindings: list[SignalBinding],
    mcu_pins: McuPinTable,
) -> list[DiagnosticItem]:
    diagnostics: list[DiagnosticItem] = []
    rules_by_gpio = {rule.gpio: rule for rule in mcu_pins.pins}

    for binding in signal_bindings:
        rule = rules_by_gpio.get(binding.mcu_gpio)
        field = f"signal_bindings.{binding.port_key}"
        if rule is None:
            diagnostics.append(
                DiagnosticItem(
                    code="MCU_PIN_UNKNOWN",
                    severity="error",
                    field=field,
                    message=(
                        f"Signal {binding.port_key!r} references unknown MCU pin {binding.mcu_gpio!r}."
                    ),
                    suggestion="Select a valid GPIO from the ESP32-S3-WROOM-1-N16R8 pin table.",
                )
            )
            continue

        if rule.restriction == "forbidden_flash_psram":
            diagnostics.append(
                DiagnosticItem(
                    code="MCU_PIN_FORBIDDEN",
                    severity="error",
                    field=field,
                    message=(
                        f"Signal {binding.port_key!r} cannot use {binding.mcu_gpio} "
                        f"(reserved for internal Flash/Octal PSRAM)."
                    ),
                    suggestion="Choose an unrestricted GPIO from mcu_esp32s3_pins.json.",
                )
            )
        elif rule.restriction == "strapping_forbidden":
            diagnostics.append(
                DiagnosticItem(
                    code="MCU_STRAPPING_FORBIDDEN",
                    severity="error",
                    field=field,
                    message=(
                        f"Signal {binding.port_key!r} cannot use strapping pin {binding.mcu_gpio}."
                    ),
                    suggestion="Avoid strapping pins (GPIO0, GPIO3, GPIO45, GPIO46); use a general GPIO.",
                )
            )
        elif rule.restriction in {"usb_native_reserved", "uart0_debug_reserved"}:
            diagnostics.append(
                DiagnosticItem(
                    code="MCU_PIN_RESERVED",
                    severity="error",
                    field=field,
                    message=(
                        f"Signal {binding.port_key!r} cannot override reserved pin {binding.mcu_gpio} "
                        f"({rule.restriction})."
                    ),
                    suggestion="Leave native USB (GPIO19/20) and UART0 debug (GPIO43/44) dedicated.",
                )
            )

        req = binding.required_capability
        if req == "ADC1" and rule.adc_unit != "ADC1":
            diagnostics.append(
                DiagnosticItem(
                    code="MCU_ADC1_REQUIRED",
                    severity="error",
                    field=field,
                    message=(
                        f"Signal {binding.port_key!r} requires ADC1, but {binding.mcu_gpio} "
                        f"has adc_unit={rule.adc_unit!r} (ADC2 cannot be used reliably with Wi-Fi)."
                    ),
                    suggestion="Assign an ADC1 pin (GPIO1–GPIO10, e.g. golden default GPIO1).",
                )
            )
        elif req not in {None, "GPIO", "ADC1"} and req not in rule.capabilities:
            diagnostics.append(
                DiagnosticItem(
                    code="MCU_CAPABILITY_MISMATCH",
                    severity="error",
                    field=field,
                    message=(
                        f"Signal {binding.port_key!r} requires capability {req!r}, which is "
                        f"not supported on {binding.mcu_gpio}."
                    ),
                    suggestion=f"Assign a GPIO supporting {req}.",
                )
            )

    return diagnostics


def _i2c_line_role(binding: SignalBinding) -> str | None:
    if binding.required_capability != "I2C":
        return None
    upper = binding.port_name.strip().upper()
    if upper == "I2C_SDA" or upper.endswith("_SDA") or upper == "SDA":
        return "I2C_SDA"
    if upper == "I2C_SCL" or upper.endswith("_SCL") or upper == "SCL":
        return "I2C_SCL"
    return None


def _check_gpio_conflicts(signal_bindings: list[SignalBinding]) -> list[DiagnosticItem]:
    diagnostics: list[DiagnosticItem] = []
    by_gpio: dict[str, list[SignalBinding]] = defaultdict(list)
    for binding in signal_bindings:
        by_gpio[binding.mcu_gpio].append(binding)

    for gpio, grp in by_gpio.items():
        if len(grp) <= 1:
            continue

        roles = {_i2c_line_role(b) for b in grp}
        if None in roles or len(roles) != 1:
            diagnostics.append(
                DiagnosticItem(
                    code="GPIO_CONFLICT",
                    severity="error",
                    field=f"signal_bindings.{gpio}",
                    message=(
                        f"Multiple non-bus or mismatched signals assigned to {gpio}: "
                        f"{[b.port_key for b in grp]}."
                    ),
                    suggestion="Assign distinct GPIOs unless sharing an I2C bus with matching SDA/SCL roles.",
                )
            )
            continue

        seen_addrs: dict[str, SignalBinding] = {}
        for binding in grp:
            if not binding.i2c_address_7bit or not binding.i2c_address_7bit.strip():
                diagnostics.append(
                    DiagnosticItem(
                        code="GPIO_CONFLICT",
                        severity="error",
                        field=f"signal_bindings.{binding.port_key}",
                        message=(
                            f"Shared I2C pin {gpio} requires explicit i2c_address_7bit on {binding.port_key!r}."
                        ),
                        suggestion="Specify distinct 7-bit I2C addresses for all devices sharing a bus.",
                    )
                )
                break
            addr = binding.i2c_address_7bit.strip().lower()
            prev = seen_addrs.get(addr)
            if prev is not None:
                if prev.block_id != binding.block_id:
                    diagnostics.append(
                        DiagnosticItem(
                            code="I2C_ADDRESS_CONFLICT",
                            severity="error",
                            field=f"signal_bindings.{gpio}",
                            message=(
                                f"Blocks {prev.block_id!r} and {binding.block_id!r} share I2C address "
                                f"{addr} on {gpio}."
                            ),
                            suggestion="Change one device's I2C address strap or move it to a separate I2C bus.",
                        )
                    )
                else:
                    diagnostics.append(
                        DiagnosticItem(
                            code="GPIO_CONFLICT",
                            severity="error",
                            field=f"signal_bindings.{gpio}",
                            message=(
                                f"Block {binding.block_id!r} binds multiple ports to {gpio}: "
                                f"{[prev.port_key, binding.port_key]}."
                            ),
                            suggestion="Bind each port on a block to its respective SDA/SCL GPIO.",
                        )
                    )
            else:
                seen_addrs[addr] = binding

    return diagnostics


def _has_pullup_to_3v3(
    target_net: NetSpec,
    all_nets: list[NetSpec],
    comp_by_ref: dict[str, ExpandedComponent],
) -> bool:
    v33_pins_by_resistor: dict[str, set[str]] = defaultdict(set)
    for net in all_nets:
        if not _is_3v3_rail_net(net):
            continue
        for pin_ref in net.pins:
            refdes, _ = _split_pin_ref(pin_ref)
            comp = comp_by_ref.get(refdes)
            if comp is not None and (
                comp.symbol_kind == "resistor" or comp.category == "resistor"
            ):
                v33_pins_by_resistor[refdes].add(pin_ref)

    for pin_ref in target_net.pins:
        refdes, _ = _split_pin_ref(pin_ref)
        other_pins = v33_pins_by_resistor.get(refdes)
        if other_pins and any(other != pin_ref for other in other_pins):
            return True
    return False


def _mcu_gpio_pin_tokens(
    components: list[ExpandedComponent],
    mcu_pins: McuPinTable,
) -> set[str]:
    mcu_comps = [
        c
        for c in components
        if c.component_id == "esp32_s3_wroom_1_n16r8" or c.category == "mcu_module"
    ]
    tokens: set[str] = set()
    for mcu in mcu_comps:
        for rule in mcu_pins.pins:
            tokens.add(f"{mcu.refdes}.{rule.gpio}")
            tokens.add(f"{mcu.refdes}.{rule.pin_num}")
    return tokens


def _check_pca9685_oe(
    circuit: ExpandedCircuit,
    components: list[ExpandedComponent],
    nets: list[NetSpec],
    comp_by_ref: dict[str, ExpandedComponent],
    mcu_gpio_tokens: set[str],
) -> list[DiagnosticItem]:
    if "servo_pca9685_8ch_split" not in circuit.block_ids:
        return []

    pca_comps = [
        c
        for c in components
        if c.component_id == "nxp_pca9685pw"
        or (c.block_id == "servo_pca9685_8ch_split" and c.category == "pwm_driver")
    ]
    if not pca_comps:
        return [
            DiagnosticItem(
                code="PCA9685_OE_UNPROTECTED",
                severity="error",
                field="blocks.servo_pca9685_8ch_split",
                message="PCA9685 component missing in servo_pca9685_8ch_split block.",
                suggestion="Include nxp_pca9685pw with OE pulled up to +3V3 and wired to an MCU GPIO.",
            )
        ]

    diagnostics: list[DiagnosticItem] = []
    for pca in pca_comps:
        oe_pins = {f"{pca.refdes}.OE", f"{pca.refdes}.23"}
        oe_nets = [net for net in nets if any(p in oe_pins for p in net.pins)]
        if not oe_nets:
            diagnostics.append(
                DiagnosticItem(
                    code="PCA9685_OE_UNPROTECTED",
                    severity="error",
                    field=f"components.{pca.refdes}.OE",
                    message=f"PCA9685 {pca.refdes}.OE is unconnected.",
                    suggestion="Wire OE to a +3V3 pull-up resistor and an unrestricted MCU GPIO.",
                )
            )
            continue

        for oe_net in oe_nets:
            has_pullup = _has_pullup_to_3v3(oe_net, nets, comp_by_ref)
            has_mcu = any(p in mcu_gpio_tokens for p in oe_net.pins)
            if not (has_pullup and has_mcu):
                missing_parts = []
                if not has_pullup:
                    missing_parts.append("+3V3 pull-up resistor")
                if not has_mcu:
                    missing_parts.append("MCU GPIO control")
                diagnostics.append(
                    DiagnosticItem(
                        code="PCA9685_OE_UNPROTECTED",
                        severity="error",
                        field=f"nets.{oe_net.name}",
                        message=(
                            f"PCA9685 {pca.refdes}.OE net {oe_net.name!r} is missing "
                            f"{' and '.join(missing_parts)}."
                        ),
                        suggestion=(
                            "Keep a 10k pull-up resistor to +3V3 on PCA9685 OE and connect it to an MCU GPIO."
                        ),
                    )
                )
    return diagnostics


def _check_i2c_pullups(
    nets: list[NetSpec],
    signal_bindings: list[SignalBinding],
    comp_by_ref: dict[str, ExpandedComponent],
    mcu_comps: list[ExpandedComponent],
) -> list[DiagnosticItem]:
    i2c_mcu_pins = {
        f"{mcu.refdes}.{b.mcu_gpio}"
        for b in signal_bindings
        if b.required_capability == "I2C"
        for mcu in mcu_comps
    }

    diagnostics: list[DiagnosticItem] = []
    for net in nets:
        upper = net.name.strip().upper()
        is_i2c_net = (
            "I2C_SDA" in upper
            or "I2C_SCL" in upper
            or any(pin in i2c_mcu_pins for pin in net.pins)
        )
        if not is_i2c_net:
            continue
        if not _has_pullup_to_3v3(net, nets, comp_by_ref):
            diagnostics.append(
                DiagnosticItem(
                    code="I2C_PULLUP_MISSING",
                    severity="error",
                    field=f"nets.{net.name}",
                    message=f"I2C net {net.name!r} has no pull-up resistor to +3V3.",
                    suggestion="Add a 4.7k pull-up resistor from this I2C line to +3V3.",
                )
            )
    return diagnostics


def _map_servo_rail_load_token(pin_ref: str, comp_by_ref: dict[str, ExpandedComponent]) -> str:
    raw_ref, _ = _split_pin_ref(pin_ref)
    comp = comp_by_ref.get(raw_ref)
    if comp is None:
        return raw_ref
    cat = comp.category.lower()
    if any(bad in cat for bad in _SENSITIVE_CATEGORIES):
        return f"U_{cat.upper()}_{comp.local_ref}"
    return comp.local_ref


def run_erc(
    circuit: ExpandedCircuit,
    mcu_pins: McuPinTable,
    battery: BatterySpec,
    actuator: ActuatorSpec,
) -> list[DiagnosticItem]:
    """Run deterministic Electrical Rule Checks independently on any ``ExpandedCircuit``."""
    components: list[ExpandedComponent] = _coerce_models(circuit.components, ExpandedComponent)
    nets: list[NetSpec] = _coerce_models(circuit.nets, NetSpec)
    pin_rows: list[PinConnectionRow] = _coerce_models(circuit.pin_rows, PinConnectionRow)
    signal_bindings: list[SignalBinding] = _coerce_models(circuit.signal_bindings, SignalBinding)
    rails: list[PowerRailInput] = _coerce_models(circuit.rails, PowerRailInput)
    ldos: list[LdoCheckInput] = _coerce_models(circuit.ldo_checks, LdoCheckInput)

    comp_by_ref = {c.refdes: c for c in components}
    pin_row_index: dict[tuple[str, str], PinConnectionRow] = {}
    for row in pin_rows:
        pin_row_index.setdefault((row.refdes, row.pin_name), row)
        pin_row_index[(row.refdes, row.pin_num)] = row

    mcu_comps = [
        c
        for c in components
        if c.component_id == "esp32_s3_wroom_1_n16r8" or c.category == "mcu_module"
    ]
    mcu_gpio_tokens = _mcu_gpio_pin_tokens(components, mcu_pins)

    diagnostics: list[DiagnosticItem] = []
    diagnostics.extend(_check_power_and_gnd_shorts(nets, comp_by_ref, pin_row_index))
    diagnostics.extend(_check_mcu_pin_guardrails(signal_bindings, mcu_pins))
    diagnostics.extend(_check_gpio_conflicts(signal_bindings))
    diagnostics.extend(_check_pca9685_oe(circuit, components, nets, comp_by_ref, mcu_gpio_tokens))
    diagnostics.extend(_check_i2c_pullups(nets, signal_bindings, comp_by_ref, mcu_comps))

    rail_loads: dict[str, list[str]] = {}
    for net in nets:
        if net.name.strip().upper().startswith("+5V_SERVO"):
            rail_loads[net.name] = [
                _map_servo_rail_load_token(pin_ref, comp_by_ref) for pin_ref in net.pins
            ]
    diagnostics.extend(validate_power_tree(rails, ldos, rail_loads, battery, actuator))

    return diagnostics
