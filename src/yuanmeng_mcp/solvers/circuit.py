"""Declarative subcircuit composer, global RefDes expander, and UTF-8 artifact exporters."""

from __future__ import annotations

import csv
import json
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any

from pydantic import BaseModel, Field

from yuanmeng_mcp.catalog.loader import CatalogRepository
from yuanmeng_mcp.models.catalog import (
    ComponentSpec,
    McuPinRule,
    McuPinTable,
    SubcircuitBlockSpec,
)
from yuanmeng_mcp.models.project import DiagnosticItem
from yuanmeng_mcp.solvers.erc import (
    ExpandedCircuit,
    ExpandedComponent,
    NetSpec,
    PinConnectionRow,
    SignalBinding,
    run_erc,
)
from yuanmeng_mcp.solvers.kinematics import KinematicsPowerResult
from yuanmeng_mcp.solvers.power import PowerRailInput

__all__ = [
    "CircuitComposeInput",
    "CircuitComposeResult",
    "ExpandedCircuit",
    "ExpandedComponent",
    "NetSpec",
    "PinConnectionRow",
    "SignalBinding",
    "compose_circuit",
]

_CANONICAL_BLOCK_ORDER: tuple[str, ...] = (
    "power_input_2s_usb_iso",
    "buck_servo_dual_5v",
    "buck_logic_3v3",
    "mcu_esp32s3_wroom_core",
    "servo_pca9685_8ch_split",
)

_MANDATORY_BLOCK_SET: frozenset[str] = frozenset(_CANONICAL_BLOCK_ORDER)

_SHARED_RAIL_NETS: frozenset[str] = frozenset(
    {
        "VBAT",
        "VIN_LOGIC",
        "VBUS_USB",
        "+3V3",
        "+5V_SERVO_L",
        "+5V_SERVO_R",
        "GND",
    }
)

_PASSIVE_SYMBOL_KINDS: frozenset[str] = frozenset({"resistor", "capacitor", "inductor"})

_PREFIX_ORDER: tuple[str, ...] = ("LED", "SW", "FB", "TP", "Q", "D", "F", "L", "J", "R", "C", "U")

_ALLOWED_BLOCK_PARAM_VALUES: dict[str, dict[str, frozenset[str]]] = {
    "power_input_2s_usb_iso": {
        "battery_connector": frozenset({"XT30", "PH2.0"}),
    },
    "buck_servo_dual_5v": {},
    "buck_logic_3v3": {},
    "mcu_esp32s3_wroom_core": {},
    "servo_pca9685_8ch_split": {
        "header_orientation": frozenset({"vertical", "right_angle"}),
    },
}


class CircuitComposeInput(BaseModel):
    """Input selection, block parameters, and GPIO overrides for circuit composition."""

    block_ids: list[str]
    block_params: dict[str, dict[str, Any]] = Field(default_factory=dict)
    signal_overrides: dict[str, str] = Field(default_factory=dict)


class CircuitComposeResult(BaseModel):
    """Result of declarative circuit composition, ERC verification, and artifact export."""

    circuit: ExpandedCircuit | None
    bom_count: int
    passive_count: int
    net_count: int
    verification_banner: str
    artifact_paths: dict[str, str]
    errors: list[DiagnosticItem]
    warnings: list[DiagnosticItem]


class _ComponentExpansion:
    """Internal expansion state for a single component instance."""

    def __init__(
        self,
        expanded: ExpandedComponent,
        spec: ComponentSpec,
        port_ids_by_pin_num: dict[str, str],
        token_to_port_id: dict[str, str],
    ) -> None:
        self.expanded = expanded
        self.spec = spec
        self.port_ids_by_pin_num = port_ids_by_pin_num
        self.token_to_port_id = token_to_port_id


def _canonicalize_block_ids(block_ids: list[str]) -> list[str]:
    unique = set(block_ids)
    rank = {bid: idx for idx, bid in enumerate(_CANONICAL_BLOCK_ORDER)}
    return sorted(unique, key=lambda bid: (0, rank[bid], bid) if bid in rank else (1, 0, bid))


def _refdes_prefix(comp: ComponentSpec, local_ref: str) -> str:
    if comp.symbol_kind == "resistor":
        return "R"
    if comp.symbol_kind == "capacitor":
        return "C"
    if comp.symbol_kind == "inductor":
        return "L"
    if comp.symbol_kind == "diode":
        return "D"
    if comp.symbol_kind == "led":
        return "LED"

    cat = comp.category.lower()
    if cat.startswith("connector"):
        return "J"
    if cat.startswith("switch"):
        return "SW"
    if cat.startswith("fuse"):
        return "F"
    if cat.startswith("mosfet") or cat.startswith("transistor"):
        return "Q"

    upper_local = local_ref.strip().upper()
    for prefix in _PREFIX_ORDER:
        if upper_local == prefix or upper_local.startswith(f"{prefix}_"):
            return prefix
    return "U"


def _resolve_component_id(
    block_id: str,
    base_component_id: str,
    block_params: dict[str, dict[str, Any]],
    default_battery_connector: str | None = None,
) -> str:
    params = block_params.get(block_id, {})
    if block_id == "servo_pca9685_8ch_split" and base_component_id == "conn_pinheader_1x03_vert":
        if params.get("header_orientation") == "right_angle":
            return "conn_pinheader_1x03_ra"
    if block_id == "power_input_2s_usb_iso" and base_component_id in {"conn_xt30pw_m", "conn_ph20_2p"}:
        connector = params.get("battery_connector", default_battery_connector)
        if connector == "PH2.0":
            return "conn_ph20_2p"
        if connector == "XT30":
            return "conn_xt30pw_m"
    return base_component_id


def _validate_inputs(
    inp: CircuitComposeInput,
    canonical_ids: list[str],
    catalog: CatalogRepository,
) -> tuple[dict[str, SubcircuitBlockSpec], list[DiagnosticItem]]:
    errors: list[DiagnosticItem] = []
    blocks: dict[str, SubcircuitBlockSpec] = {}

    for bid in canonical_ids:
        try:
            blocks[bid] = catalog.get_block(bid)
        except KeyError:
            errors.append(
                DiagnosticItem(
                    code="UNKNOWN_BLOCK",
                    severity="error",
                    field="block_ids",
                    message=f"Unknown subcircuit block_id {bid!r}.",
                    suggestion="Query available blocks via catalog_query(category='block').",
                )
            )

    missing_mandatory = [
        bid for bid in _CANONICAL_BLOCK_ORDER if bid in _MANDATORY_BLOCK_SET and bid not in blocks
    ]
    if missing_mandatory and not errors:
        for bid in missing_mandatory:
            errors.append(
                DiagnosticItem(
                    code="MISSING_MANDATORY_BLOCK",
                    severity="error",
                    field="block_ids",
                    message=f"Mandatory core subcircuit block {bid!r} is missing.",
                    suggestion=f"Include all 5 mandatory blocks: {list(_CANONICAL_BLOCK_ORDER)}.",
                )
            )

    for bid in sorted(inp.block_params):
        params = inp.block_params[bid]
        if bid not in blocks:
            errors.append(
                DiagnosticItem(
                    code="UNKNOWN_BLOCK",
                    severity="error",
                    field=f"block_params.{bid}",
                    message=f"block_params references unrequested or unknown block {bid!r}.",
                )
            )
            continue
        allowed_params = _ALLOWED_BLOCK_PARAM_VALUES.get(bid, {})
        for key in sorted(params):
            if key not in allowed_params:
                errors.append(
                    DiagnosticItem(
                        code="INVALID_BLOCK_PARAM",
                        severity="error",
                        field=f"block_params.{bid}.{key}",
                        message=f"Unsupported parameter {key!r} for block {bid!r}.",
                        suggestion=(
                            f"Allowed parameters for {bid!r}: {sorted(allowed_params)}."
                            if allowed_params
                            else f"Block {bid!r} does not accept any runtime parameters."
                        ),
                    )
                )
                continue
            val = params[key]
            allowed_values = allowed_params[key]
            if not isinstance(val, str) or val not in allowed_values:
                errors.append(
                    DiagnosticItem(
                        code="INVALID_BLOCK_PARAM",
                        severity="error",
                        field=f"block_params.{bid}.{key}",
                        message=(
                            f"Unsupported {key} {val!r} for block {bid!r}; "
                            f"expected one of {sorted(allowed_values)}."
                        ),
                    )
                )

    valid_signal_keys = {
        f"{bid}.{port.port_name}"
        for bid, blk in blocks.items()
        for port in blk.external_ports
        if port.port_kind == "signal"
    }
    for key in sorted(inp.signal_overrides):
        if key not in valid_signal_keys:
            errors.append(
                DiagnosticItem(
                    code="UNKNOWN_SIGNAL_PORT",
                    severity="error",
                    field=f"signal_overrides.{key}",
                    message=f"Signal override key {key!r} does not match any signal external port.",
                    suggestion=f"Valid signal ports: {sorted(valid_signal_keys)}.",
                )
            )

    return blocks, errors


def _build_pin_maps(refdes: str, spec: ComponentSpec) -> tuple[dict[str, str], dict[str, str]]:
    name_counts = Counter(pin.pin_name for pin in spec.pins)
    port_ids_by_pin_num: dict[str, str] = {}
    token_to_port_id: dict[str, str] = {}

    for pin in spec.pins:
        port_id = (
            f"{refdes}.{pin.pin_name}"
            if name_counts[pin.pin_name] == 1
            else f"{refdes}.{pin.pin_num}"
        )
        port_ids_by_pin_num[pin.pin_num] = port_id
        token_to_port_id[pin.pin_num] = port_id
        if name_counts[pin.pin_name] == 1:
            token_to_port_id[pin.pin_name] = port_id
    return port_ids_by_pin_num, token_to_port_id


def _resolve_block_pin(
    block_id: str,
    pin_ref: str,
    by_local: dict[tuple[str, str], _ComponentExpansion],
) -> str:
    if "." not in pin_ref:
        raise ValueError(f"Invalid pin_ref {pin_ref!r} in block {block_id!r}")
    local_ref, pin_tok = pin_ref.split(".", 1)
    comp_exp = by_local.get((block_id, local_ref))
    if comp_exp is None:
        raise ValueError(f"Unknown local_ref {local_ref!r} in block {block_id!r} ({pin_ref!r})")
    port_id = comp_exp.token_to_port_id.get(pin_tok)
    if port_id is None:
        raise ValueError(
            f"Unknown pin {pin_tok!r} on {local_ref!r} ({comp_exp.expanded.component_id!r}) in block {block_id!r}"
        )
    return port_id


def _build_power_rails(blocks: dict[str, SubcircuitBlockSpec]) -> list[PowerRailInput]:
    buck_servo = blocks["buck_servo_dual_5v"]
    buck_logic = blocks["buck_logic_3v3"]
    mcu_blk = blocks["mcu_esp32s3_wroom_core"]
    sr = buck_servo.electrical_ratings
    lr = buck_logic.electrical_ratings
    logic_peak_a = mcu_blk.electrical_ratings.get("i_peak_a", 0.5)

    return [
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


def _build_verification_banner(verification_statuses: dict[str, str]) -> str:
    pending = [
        bid
        for bid, status in verification_statuses.items()
        if status == "vendor_ref_pending_ee_review"
    ]
    if pending:
        return (
            "⚠️ 注意：以下电路模块参考原厂典型应用电路，状态为 vendor_ref_pending_ee_review，"
            f"待电子工程师复核后方可投板制样：{', '.join(pending)}"
        )
    return "✅ 所有电路模块已通过电子工程师核验（ee_verified）。"


def _expand_nets_and_signals(
    canonical_ids: list[str],
    blocks: dict[str, SubcircuitBlockSpec],
    by_local: dict[tuple[str, str], _ComponentExpansion],
    inp: CircuitComposeInput,
    mcu_pins: McuPinTable,
) -> tuple[list[NetSpec], list[SignalBinding], dict[str, set[str]], list[DiagnosticItem]]:
    """Expand internal/shared nets and bind signal external ports onto MCU GPIOs."""
    errors: list[DiagnosticItem] = []

    # Track non-shared internal net name collisions across distinct blocks so internal nets stay isolated.
    internal_name_blocks: dict[str, set[str]] = defaultdict(set)
    for bid in canonical_ids:
        for net in blocks[bid].internal_nets:
            if net.name not in _SHARED_RAIL_NETS:
                internal_name_blocks[net.name].add(bid)

    # Disjoint-set union over group IDs so shared pins/rails merge cleanly without duplicating pins.
    parent: dict[int, int] = {}
    group_name: dict[int, str] = {}
    group_domain: dict[int, str | None] = {}
    group_priority: dict[int, tuple[int, int]] = {}
    group_pins: dict[int, list[str]] = {}
    pin_to_group: dict[str, int] = {}
    shared_groups: dict[str, int] = {}
    next_gid = 0

    def find(g: int) -> int:
        while parent[g] != g:
            parent[g] = parent[parent[g]]
            g = parent[g]
        return g

    def create_group(name: str, domain: str | None, priority: tuple[int, int]) -> int:
        nonlocal next_gid
        gid = next_gid
        next_gid += 1
        parent[gid] = gid
        group_name[gid] = name
        group_domain[gid] = domain
        group_priority[gid] = priority
        group_pins[gid] = []
        return gid

    def merge_groups(g1: int, g2: int) -> int:
        r1, r2 = find(g1), find(g2)
        if r1 == r2:
            return r1
        # Keep the higher-priority group's name/domain (lower tuple sorts first).
        if group_priority[r2] < group_priority[r1]:
            r1, r2 = r2, r1
        parent[r2] = r1
        for pin in group_pins[r2]:
            if pin not in group_pins[r1]:
                group_pins[r1].append(pin)
            pin_to_group[pin] = r1
        group_pins[r2] = []
        if group_domain[r1] is None:
            group_domain[r1] = group_domain[r2]
        return r1

    def attach_pin(gid: int, port_id: str) -> int:
        root = find(gid)
        existing = pin_to_group.get(port_id)
        if existing is not None:
            return merge_groups(root, existing)
        group_pins[root].append(port_id)
        pin_to_group[port_id] = root
        return root

    order_counter = 0
    for bid in canonical_ids:
        blk = blocks[bid]
        for net in blk.internal_nets:
            if net.name in _SHARED_RAIL_NETS:
                if net.name not in shared_groups:
                    shared_groups[net.name] = create_group(
                        net.name, net.power_domain, (0, order_counter)
                    )
                    order_counter += 1
                gid = shared_groups[net.name]
            else:
                disambig = (
                    net.name
                    if len(internal_name_blocks[net.name]) == 1
                    else f"{bid}__{net.name}"
                )
                gid = create_group(disambig, net.power_domain, (2, order_counter))
                order_counter += 1
            for endpoint in net.pins:
                port_id = _resolve_block_pin(bid, endpoint, by_local)
                gid = attach_pin(gid, port_id)

        for port in blk.external_ports:
            if port.port_kind in {"power", "gnd"}:
                port_id = _resolve_block_pin(bid, port.pin_ref, by_local)
                if port.port_name not in shared_groups:
                    shared_groups[port.port_name] = create_group(
                        port.port_name, port.power_domain, (0, order_counter)
                    )
                    order_counter += 1
                attach_pin(shared_groups[port.port_name], port_id)

    # Bind signal ports onto MCU GPIOs.
    mcu_exp = next(
        (
            exp
            for exp in by_local.values()
            if exp.expanded.component_id == "esp32_s3_wroom_1_n16r8"
            or exp.expanded.category == "mcu_module"
        ),
        None,
    )
    signal_bindings: list[SignalBinding] = []
    binding_port_pins: dict[str, set[str]] = defaultdict(set)

    for bid in canonical_ids:
        blk = blocks[bid]
        for port in blk.external_ports:
            if port.port_kind != "signal":
                continue
            port_key = f"{bid}.{port.port_name}"
            mcu_gpio = inp.signal_overrides.get(port_key)
            if mcu_gpio is None:
                mcu_gpio = mcu_pins.golden_defaults.get(port_key)
            if mcu_gpio is None:
                errors.append(
                    DiagnosticItem(
                        code="SIGNAL_BINDING_MISSING",
                        severity="error",
                        field=f"signal_overrides.{port_key}",
                        message=(
                            f"No golden default or signal override found for external port {port_key!r}."
                        ),
                        suggestion=f"Provide signal_overrides[{port_key!r}] in CircuitComposeInput.",
                    )
                )
                continue

            binding = SignalBinding(
                port_key=port_key,
                block_id=bid,
                port_name=port.port_name,
                mcu_gpio=mcu_gpio,
                required_capability=port.required_capability,
                i2c_address_7bit=port.i2c_address_7bit,
            )
            signal_bindings.append(binding)

            src_port_id = _resolve_block_pin(bid, port.pin_ref, by_local)
            binding_port_pins[port_key].add(src_port_id)
            src_gid = pin_to_group.get(src_port_id)
            if src_gid is None:
                src_gid = create_group(port.port_name, port.power_domain, (1, order_counter))
                order_counter += 1
                src_gid = attach_pin(src_gid, src_port_id)
            else:
                # Signal-port nets take precedence over non-signal internal names when merging.
                root = find(src_gid)
                group_priority[root] = (1, group_priority[root][1])

            if mcu_exp is not None and mcu_gpio in mcu_exp.token_to_port_id:
                mcu_port_id = mcu_exp.token_to_port_id[mcu_gpio]
                binding_port_pins[port_key].add(mcu_port_id)
                attach_pin(src_gid, mcu_port_id)

    # Materialize nets in deterministic root-group order.
    nets: list[NetSpec] = []
    seen_roots: set[int] = set()
    used_names: set[str] = set()
    for gid in range(next_gid):
        root = find(gid)
        if root in seen_roots:
            continue
        seen_roots.add(root)
        pins = group_pins[root]
        if not pins:
            continue
        name = group_name[root]
        if name in used_names:
            suffix = 2
            while f"{name}_{suffix}" in used_names:
                suffix += 1
            name = f"{name}_{suffix}"
        used_names.add(name)
        nets.append(NetSpec(name=name, pins=list(pins), power_domain=group_domain[root]))

    return nets, signal_bindings, binding_port_pins, errors


def _build_pin_rows(
    expansions: list[_ComponentExpansion],
    nets: list[NetSpec],
    signal_bindings: list[SignalBinding],
    binding_port_pins: dict[str, set[str]],
    erc_errors: list[DiagnosticItem],
    mcu_pins: McuPinTable,
) -> list[PinConnectionRow]:
    pin_to_net: dict[str, str] = {}
    for net in nets:
        for pin in net.pins:
            pin_to_net[pin] = net.name

    mcu_rule_by_gpio: dict[str, McuPinRule] = {r.gpio: r for r in mcu_pins.pins}
    bound_mcu_gpios = {b.mcu_gpio for b in signal_bindings}

    errored_fields = {e.field or "" for e in erc_errors if e.severity == "error"}
    errored_pins: set[str] = set()
    for b in signal_bindings:
        if (
            f"signal_bindings.{b.port_key}" in errored_fields
            or f"signal_bindings.{b.mcu_gpio}" in errored_fields
        ):
            errored_pins.update(binding_port_pins.get(b.port_key, set()))

    errored_nets = {
        field.removeprefix("nets.")
        for field in errored_fields
        if field.startswith("nets.")
    }

    rows: list[PinConnectionRow] = []
    for comp_exp in expansions:
        comp = comp_exp.expanded
        is_mcu = comp.component_id == "esp32_s3_wroom_1_n16r8" or comp.category == "mcu_module"
        for pin in comp_exp.spec.pins:
            port_id = comp_exp.port_ids_by_pin_num[pin.pin_num]
            net_name = pin_to_net.get(port_id, "UNCONNECTED")
            mcu_rule = mcu_rule_by_gpio.get(pin.pin_name) if is_mcu else None

            if port_id in errored_pins or net_name in errored_nets:
                guard_status = "error"
            elif net_name == "UNCONNECTED":
                if mcu_rule is not None and mcu_rule.restriction != "none":
                    guard_status = "reserved"
                elif not pin.mandatory or pin.electrical_type == "no_connect":
                    guard_status = "unconnected_optional"
                else:
                    guard_status = "error"
            elif mcu_rule is not None and mcu_rule.restriction != "none":
                guard_status = "error" if pin.pin_name in bound_mcu_gpios else "reserved"
            else:
                guard_status = "ok"

            rows.append(
                PinConnectionRow(
                    refdes=comp.refdes,
                    component_id=comp.component_id,
                    pin_num=pin.pin_num,
                    pin_name=pin.pin_name,
                    net_name=net_name,
                    electrical_type=pin.electrical_type,
                    guard_status=guard_status,
                )
            )
    return rows


def _node_dimensions(comp: ExpandedComponent, port_count: int) -> tuple[int, int]:
    if comp.symbol_kind != "ic_box":
        return 48, 24
    pin_pairs = max(1, (port_count + 1) // 2)
    return 140, max(48, 30 + 18 * pin_pairs)


def _build_intra_block_edges(
    block_id: str,
    net_name: str,
    block_pins: list[str],
    start_idx: int,
) -> list[dict[str, Any]]:
    """Build non-self-loop edges covering all ``block_pins`` inside one block."""
    pins_by_node: dict[str, list[str]] = defaultdict(list)
    for pid in block_pins:
        pins_by_node[pid.split(".", 1)[0]].append(pid)

    node_lists = list(pins_by_node.values())
    edges: list[dict[str, Any]] = []
    idx = start_idx

    if len(node_lists) >= 2:
        hub0 = node_lists[0][0]
        hub1 = node_lists[1][0]
        for other_pins in node_lists[1:]:
            for target_pid in other_pins:
                edges.append(
                    {
                        "id": f"e_{block_id}_{idx}",
                        "net": net_name,
                        "sources": [hub0],
                        "targets": [target_pid],
                    }
                )
                idx += 1
        for extra_pid in node_lists[0][1:]:
            edges.append(
                {
                    "id": f"e_{block_id}_{idx}",
                    "net": net_name,
                    "sources": [hub1],
                    "targets": [extra_pid],
                }
            )
            idx += 1
    elif len(block_pins) >= 2:
        anchor = block_pins[0]
        for target_pid in block_pins[1:]:
            edges.append(
                {
                    "id": f"e_{block_id}_{idx}",
                    "net": net_name,
                    "sources": [anchor],
                    "targets": [target_pid],
                }
            )
            idx += 1
    return edges


def _build_schematic_graph(
    canonical_ids: list[str],
    blocks: dict[str, SubcircuitBlockSpec],
    expansions: list[_ComponentExpansion],
    nets: list[NetSpec],
    verification_banner: str,
) -> dict[str, Any]:
    comp_by_ref = {exp.expanded.refdes: exp.expanded for exp in expansions}
    exps_by_block: dict[str, list[_ComponentExpansion]] = defaultdict(list)
    for exp in expansions:
        exps_by_block[exp.expanded.block_id].append(exp)

    edges_by_block: dict[str, list[dict[str, Any]]] = defaultdict(list)
    labels_by_block: dict[str, list[dict[str, str]]] = defaultdict(list)

    for net in nets:
        pins_by_block: dict[str, list[str]] = defaultdict(list)
        for pid in net.pins:
            refdes = pid.split(".", 1)[0]
            comp = comp_by_ref[refdes]
            pins_by_block[comp.block_id].append(pid)

        is_shared_rail = net.name in _SHARED_RAIL_NETS
        is_cross_block = len(pins_by_block) > 1

        for bid, block_pins in pins_by_block.items():
            if is_shared_rail or is_cross_block or len(block_pins) == 1:
                for pid in block_pins:
                    labels_by_block[bid].append({"net": net.name, "port_id": pid})
            if not is_shared_rail and len(block_pins) >= 2:
                new_edges = _build_intra_block_edges(
                    bid, net.name, block_pins, len(edges_by_block[bid])
                )
                edges_by_block[bid].extend(new_edges)

    graph_blocks: list[dict[str, Any]] = []
    for bid in canonical_ids:
        blk = blocks[bid]
        nodes: list[dict[str, Any]] = []
        for exp in exps_by_block[bid]:
            comp = exp.expanded
            ports = [
                {
                    "id": exp.port_ids_by_pin_num[pin.pin_num],
                    "name": pin.pin_name,
                    "pin_num": pin.pin_num,
                }
                for pin in exp.spec.pins
            ]
            width, height = _node_dimensions(comp, len(ports))
            nodes.append(
                {
                    "id": comp.refdes,
                    "refdes": comp.refdes,
                    "value": comp.value,
                    "symbol_kind": comp.symbol_kind,
                    "width": width,
                    "height": height,
                    "ports": ports,
                }
            )
        graph_blocks.append(
            {
                "id": bid,
                "name": blk.name,
                "nodes": nodes,
                "edges": edges_by_block[bid],
                "net_labels": labels_by_block[bid],
            }
        )

    return {
        "verification_banner": verification_banner,
        "blocks": graph_blocks,
    }


def _write_artifacts(
    artifact_dir: Path,
    circuit: ExpandedCircuit,
    canonical_ids: list[str],
    blocks: dict[str, SubcircuitBlockSpec],
    expansions: list[_ComponentExpansion],
    verification_banner: str,
) -> dict[str, str]:
    bom_path = artifact_dir / "bom.csv"
    with bom_path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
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
        )
        for comp in circuit.components:
            status = circuit.verification_statuses[comp.block_id]
            status_cell = (
                f"{status} (待电子工程师复核)"
                if status == "vendor_ref_pending_ee_review"
                else status
            )
            writer.writerow(
                [
                    comp.refdes,
                    comp.block_id,
                    comp.value,
                    comp.package,
                    comp.component_id,
                    comp.role,
                    comp.procurement_ref,
                    "true" if comp.datasheet_verified else "false",
                    status_cell,
                ]
            )

    netlist_path = artifact_dir / "netlist.json"
    netlist_payload = {
        "verification_banner": verification_banner,
        "nets": [
            {
                "name": net.name,
                "power_domain": net.power_domain,
                "pins": net.pins,
            }
            for net in circuit.nets
        ],
    }
    netlist_path.write_text(
        json.dumps(netlist_payload, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )

    pinmap_path = artifact_dir / "pinmap.md"
    pinmap_lines = [
        "# Circuit Pinmap & Electrical Guardrail Report",
        "",
        f"> **Review Status:** {verification_banner}",
        "",
        "## Signal Bindings (MCU GPIO Assignments)",
        "",
        "| Port Key | Block | Port | MCU GPIO | Required Capability | 7-bit I2C Addr |",
        "| --- | --- | --- | --- | --- | --- |",
    ]
    for binding in circuit.signal_bindings:
        pinmap_lines.append(
            f"| {binding.port_key} | {binding.block_id} | {binding.port_name} | "
            f"{binding.mcu_gpio} | {binding.required_capability or '-'} | "
            f"{binding.i2c_address_7bit or '-'} |"
        )
    pinmap_lines.extend(
        [
            "",
            "## Full Pin Connectivity Table",
            "",
            "| RefDes | Component ID | Pin # | Pin Name | Net | Electrical Type | Guard Status |",
            "| --- | --- | --- | --- | --- | --- | --- |",
        ]
    )
    for row in circuit.pin_rows:
        pinmap_lines.append(
            f"| {row.refdes} | {row.component_id} | {row.pin_num} | "
            f"{row.pin_name} | {row.net_name} | {row.electrical_type} | {row.guard_status} |"
        )
    pinmap_path.write_text("\n".join(pinmap_lines) + "\n", encoding="utf-8")

    graph_path = artifact_dir / "schematic_graph.json"
    graph_payload = _build_schematic_graph(
        canonical_ids, blocks, expansions, circuit.nets, verification_banner
    )
    graph_path.write_text(
        json.dumps(graph_payload, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )

    return {
        "bom.csv": str(bom_path),
        "netlist.json": str(netlist_path),
        "pinmap.md": str(pinmap_path),
        "schematic_graph.json": str(graph_path),
    }


def compose_circuit(
    inp: CircuitComposeInput,
    kinematics: KinematicsPowerResult | None,
    catalog: CatalogRepository,
    artifact_dir: Path,
) -> CircuitComposeResult:
    """Deterministically compose subcircuit blocks, run ERC, and export UTF-8 artifacts."""
    out_dir = Path(artifact_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    if kinematics is None or any(e.severity == "error" for e in kinematics.errors):
        return CircuitComposeResult(
            circuit=None,
            bom_count=0,
            passive_count=0,
            net_count=0,
            verification_banner="⚠️ 未生成电路（上游 kinematics_power 阶段无效或存在错误，待电子工程师复核）。",
            artifact_paths={},
            errors=[
                DiagnosticItem(
                    code="UPSTREAM_STAGE_INVALID",
                    severity="error",
                    field="kinematics",
                    message=(
                        "Upstream kinematics_power stage is missing or contains errors; "
                        "cannot compose circuit."
                    ),
                    suggestion="Run kinematics_and_power_solve cleanly with zero errors first.",
                )
            ],
            warnings=[],
        )

    canonical_ids = _canonicalize_block_ids(inp.block_ids)
    blocks, input_errors = _validate_inputs(inp, canonical_ids, catalog)
    if input_errors:
        return CircuitComposeResult(
            circuit=None,
            bom_count=0,
            passive_count=0,
            net_count=0,
            verification_banner="⚠️ 未生成电路（模块或参数校验失败，待电子工程师复核）。",
            artifact_paths={},
            errors=input_errors,
            warnings=[],
        )

    battery = catalog.get_battery(kinematics.battery_id)
    actuator = catalog.get_actuator(kinematics.actuator_id)
    mcu_pins = catalog.get_mcu_pin_table()

    compose_warnings: list[DiagnosticItem] = []
    power_params = inp.block_params.get("power_input_2s_usb_iso", {})
    explicit_connector = power_params.get("battery_connector")
    if explicit_connector is not None and explicit_connector != battery.connector:
        compose_warnings.append(
            DiagnosticItem(
                code="BATTERY_CONNECTOR_MISMATCH",
                severity="warning",
                field="block_params.power_input_2s_usb_iso.battery_connector",
                message=(
                    f"Explicit battery_connector {explicit_connector!r} differs from "
                    f"selected battery {battery.id!r} connector {battery.connector!r}; "
                    "honoring explicit override."
                ),
                suggestion=(
                    f"Omit battery_connector or set it to {battery.connector!r} "
                    f"to match {battery.id!r}."
                ),
            )
        )

    counters: dict[str, int] = defaultdict(int)
    expansions: list[_ComponentExpansion] = []
    by_local: dict[tuple[str, str], _ComponentExpansion] = {}

    for bid in canonical_ids:
        blk = blocks[bid]
        for inst in blk.internal_components:
            comp_id = _resolve_component_id(
                bid,
                inst.component_id,
                inp.block_params,
                default_battery_connector=battery.connector,
            )
            comp_spec = catalog.get_component(comp_id)
            prefix = _refdes_prefix(comp_spec, inst.local_ref)
            counters[prefix] += 1
            refdes = f"{prefix}{counters[prefix]}"

            expanded_comp = ExpandedComponent(
                refdes=refdes,
                block_id=bid,
                local_ref=inst.local_ref,
                component_id=comp_spec.id,
                category=comp_spec.category,
                symbol_kind=comp_spec.symbol_kind,
                value=inst.value_override if inst.value_override is not None else comp_spec.value,
                package=comp_spec.package,
                role=inst.role,
                procurement_ref=comp_spec.procurement_ref,
                datasheet_url=comp_spec.datasheet_url,
                datasheet_page=inst.datasheet_page or comp_spec.datasheet_page,
                datasheet_verified=comp_spec.datasheet_verified,
            )
            port_ids_by_pin_num, token_to_port_id = _build_pin_maps(refdes, comp_spec)
            exp = _ComponentExpansion(
                expanded=expanded_comp,
                spec=comp_spec,
                port_ids_by_pin_num=port_ids_by_pin_num,
                token_to_port_id=token_to_port_id,
            )
            expansions.append(exp)
            by_local[(bid, inst.local_ref)] = exp

    nets, signal_bindings, binding_port_pins, binding_errors = _expand_nets_and_signals(
        canonical_ids, blocks, by_local, inp, mcu_pins
    )
    rails = _build_power_rails(blocks)
    verification_statuses = {bid: blocks[bid].verification_status for bid in canonical_ids}
    verification_banner = _build_verification_banner(verification_statuses)

    initial_rows = _build_pin_rows(
        expansions, nets, signal_bindings, binding_port_pins, binding_errors, mcu_pins
    )
    circuit = ExpandedCircuit(
        block_ids=canonical_ids,
        components=[e.expanded for e in expansions],
        nets=nets,
        pin_rows=initial_rows,
        signal_bindings=signal_bindings,
        rails=rails,
        ldo_checks=[],
        verification_statuses=verification_statuses,
    )

    erc_diags = run_erc(circuit, mcu_pins, battery, actuator)
    all_diags = [*compose_warnings, *binding_errors, *erc_diags]
    errors = [d for d in all_diags if d.severity == "error"]
    warnings = [d for d in all_diags if d.severity == "warning"]

    final_rows = _build_pin_rows(
        expansions, nets, signal_bindings, binding_port_pins, errors, mcu_pins
    )
    circuit = circuit.model_copy(update={"pin_rows": final_rows})

    artifact_paths = _write_artifacts(
        out_dir, circuit, canonical_ids, blocks, expansions, verification_banner
    )

    passive_count = sum(
        1 for comp in circuit.components if comp.symbol_kind in _PASSIVE_SYMBOL_KINDS
    )

    return CircuitComposeResult(
        circuit=circuit,
        bom_count=len(circuit.components),
        passive_count=passive_count,
        net_count=len(circuit.nets),
        verification_banner=verification_banner,
        artifact_paths=artifact_paths,
        errors=errors,
        warnings=warnings,
    )
