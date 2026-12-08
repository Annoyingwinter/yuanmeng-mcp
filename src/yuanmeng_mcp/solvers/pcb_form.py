"""PCB form solver: board frame, upstream/cavity/edge guards, edge-part placement and keepouts.

Board frame (see the M2 global constraints): ``X`` runs along the board length ``0..L`` with the
rear edge at ``X=0`` and the front edge at ``X=L``; ``Y`` runs along the width ``0..W`` with the
right edge at ``Y=0`` and the left edge at ``Y=W``; ``Z`` points up with the board's bottom face at
``Z=0``. Rotations are degrees counter-clockwise viewed from ``+Z``. Footprint-local points from
``.kicad_mod`` files are KiCad y-down, so a local point ``(px, py)`` becomes ``(px, -py)`` before it
is rotated and translated into the board frame.

Placement phases:
  1. edge phase (``_place_edge_parts``): mounting-hole frame, rear/front edge parts, servo
     header banks along the side edges and the ESP32 module at its antenna edge;
  2. interior phase (``_place_interior_parts``): hook for the interior packing added later.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal

from pydantic import BaseModel, Field

from yuanmeng_mcp.catalog.loader import CatalogRepository
from yuanmeng_mcp.models.catalog import ComponentSpec, FootprintGeometry
from yuanmeng_mcp.models.project import DiagnosticItem
from yuanmeng_mcp.solvers.circuit import _build_verification_banner
from yuanmeng_mcp.solvers.erc import ExpandedCircuit, ExpandedComponent
from yuanmeng_mcp.solvers.kinematics import KinematicsPowerResult

EdgeSlot = Literal[
    "front",
    "front_left",
    "front_center",
    "front_right",
    "rear",
    "rear_left",
    "rear_center",
    "rear_right",
    "left",
    "right",
]
Edge = Literal["front", "rear", "left", "right"]

KICAD_PCB_DISCLAIMER = (
    "v1 exports board.kicad_pcb with placement and ratsnest only (no traces) and without a "
    ".kicad_sch schematic: EasyEDA Pro / KiCad will show no schematic back-annotation. Circuit "
    "blocks are vendor_ref_pending_ee_review — have an electronics engineer review before "
    "fabrication."
)

DEFAULT_EDGE_ASSIGNMENTS: dict[str, EdgeSlot] = {
    "usb_c": "rear_center",
    "power_switch": "rear_left",
    "battery_conn": "rear_right",
    "servo_headers_left": "left",
    "servo_headers_right": "right",
    "esp32_antenna": "front",
}

# Edge parts are recognised by (block_id, local_ref) as defined in catalog/data/blocks/*.json.
MCU_BLOCK_ID = "mcu_esp32s3_wroom_core"
POWER_BLOCK_ID = "power_input_2s_usb_iso"
SERVO_BLOCK_ID = "servo_pca9685_8ch_split"
ESP32_LOCAL_REF = "U_MCU"
EDGE_GROUP_PARTS: dict[str, tuple[tuple[str, str], ...]] = {
    "usb_c": ((MCU_BLOCK_ID, "J_USBC"),),
    "power_switch": ((POWER_BLOCK_ID, "SW_PWR"),),
    "battery_conn": ((POWER_BLOCK_ID, "J_BAT"),),
    # Index 0 is the front-most header (L0/R0 = front hip, L3/R3 = rear knee).
    "servo_headers_left": tuple((SERVO_BLOCK_ID, f"J_SRV_L{i}") for i in range(4)),
    "servo_headers_right": tuple((SERVO_BLOCK_ID, f"J_SRV_R{i}") for i in range(4)),
    "esp32_antenna": ((MCU_BLOCK_ID, ESP32_LOCAL_REF),),
}
BATTERY_CONNECTOR_IDS = frozenset({"conn_xt30pw_m", "conn_ph20_2p"})
SERVO_GROUPS = ("servo_headers_left", "servo_headers_right")

HOLE_INSET_MM = 4.0
HOLE_KEEPOUT_RADIUS_MM = 2.8
SERVO_BANK_SPAN_FRACTION = (0.2, 0.8)

_SLOT_ALIASES: dict[str, str] = {"front": "front_center", "rear": "rear_center"}
_CANONICAL_SLOTS = (
    "rear_left",
    "rear_center",
    "rear_right",
    "front_left",
    "front_center",
    "front_right",
    "left",
    "right",
)
_EDGE_NORMALS: dict[Edge, tuple[int, int]] = {
    "rear": (-1, 0),
    "front": (1, 0),
    "right": (0, -1),
    "left": (0, 1),
}
_EPS = 1e-9


class PcbFormInput(BaseModel):
    """User-adjustable board form parameters."""

    board_length_mm: float | None = Field(default=None, gt=0, allow_inf_nan=False)
    board_width_mm: float | None = Field(default=None, gt=0, allow_inf_nan=False)
    board_thickness_mm: float = Field(default=1.6, gt=0, allow_inf_nan=False)
    corner_radius_mm: float = Field(default=3.0, ge=0, allow_inf_nan=False)
    mounting_hole_dia_mm: float = Field(default=2.7, gt=0, allow_inf_nan=False)
    target_layers: Literal[2, 4] = 2
    edge_assignments: dict[str, EdgeSlot] = Field(default_factory=dict)


class MountingHole(BaseModel):
    id: str
    x_mm: float
    y_mm: float
    drill_mm: float
    keepout_radius_mm: float


class PlacedComponent(BaseModel):
    refdes: str
    local_ref: str
    block_id: str
    component_id: str
    kicad_footprint_ref: str
    value: str
    procurement_ref: str
    x_mm: float
    y_mm: float
    rotation_deg: float
    side: Literal["top"] = "top"
    courtyard_board_mm: tuple[float, float, float, float]
    height_mm: float
    zone: str


class MatingKeepoutBox(BaseModel):
    refdes: str
    label: str
    min_xyz_mm: tuple[float, float, float]
    max_xyz_mm: tuple[float, float, float]
    direction: Literal["+Z", "edge_outward"]


class KeepoutZone2D(BaseModel):
    name: str
    x_min_mm: float
    y_min_mm: float
    x_max_mm: float
    y_max_mm: float
    reason: str


class PowerCorridorReport(BaseModel):
    rail_net: str
    min_width_mm: float
    passed: bool
    corridor_rect_mm: tuple[float, float, float, float]


class PcbFormResult(BaseModel):
    board_length_mm: float
    board_width_mm: float
    board_thickness_mm: float
    corner_radius_mm: float
    target_layers: int
    cavity_max_mm: tuple[float, float]
    mounting_holes: list[MountingHole] = Field(default_factory=list)
    placements: list[PlacedComponent] = Field(default_factory=list)
    antenna_keepout: KeepoutZone2D | None = None
    mating_keepouts: list[MatingKeepoutBox] = Field(default_factory=list)
    power_corridors: list[PowerCorridorReport] = Field(default_factory=list)
    pca9685_rotation_deg: float = 0.0
    ratsnest_crossings: int = 0
    courtyard_area_ratio: float = 0.0
    kicad_pcb_disclaimer: str = KICAD_PCB_DISCLAIMER
    verification_banner: str
    errors: list[DiagnosticItem] = Field(default_factory=list)
    warnings: list[DiagnosticItem] = Field(default_factory=list)


# --------------------------------------------------------------------------- geometry helpers

Rect = tuple[float, float, float, float]


def _cos_sin(rotation_deg: float) -> tuple[float, float]:
    quarter = rotation_deg % 360.0
    exact = {0.0: (1.0, 0.0), 90.0: (0.0, 1.0), 180.0: (-1.0, 0.0), 270.0: (0.0, -1.0)}
    if quarter in exact:
        return exact[quarter]
    a = math.radians(rotation_deg)
    return math.cos(a), math.sin(a)


def _local_vec_to_board(vx: float, vy: float, rotation_deg: float) -> tuple[float, float]:
    """Rotate a footprint-local (KiCad y-down) vector into the board frame."""
    c, s = _cos_sin(rotation_deg)
    bx, by = vx, -vy
    return bx * c - by * s, bx * s + by * c


def _rect_to_board(rect: Rect, x_mm: float, y_mm: float, rotation_deg: float) -> Rect:
    xs: list[float] = []
    ys: list[float] = []
    for px, py in ((rect[0], rect[1]), (rect[2], rect[1]), (rect[2], rect[3]), (rect[0], rect[3])):
        bx, by = _local_vec_to_board(px, py, rotation_deg)
        xs.append(x_mm + bx)
        ys.append(y_mm + by)
    return (min(xs), min(ys), max(xs), max(ys))


def local_occupancy_bbox(fp: FootprintGeometry) -> Rect:
    """Local body bbox: courtyard minus keepout-zone regions (see ``parse_footprint``)."""
    return fp.occupancy_bbox_mm or fp.courtyard_bbox_mm


def footprint_board_aabb(
    fp: FootprintGeometry, x_mm: float, y_mm: float, rotation_deg: float
) -> Rect:
    """Board-frame AABB of the footprint's occupancy rectangle placed at ``(x, y, rotation)``.

    The four corners are mapped ``(px, py) -> (px, -py)`` and then rotated CCW. For footprints
    without keepout zones the occupancy rectangle is the F.CrtYd bbox; for the ESP32 module it is
    the module body (its antenna clearance is reported separately as ``antenna_keepout``).
    """
    return _rect_to_board(local_occupancy_bbox(fp), x_mm, y_mm, rotation_deg)


def _local_facing(fp: FootprintGeometry) -> tuple[int, int]:
    """Unit axis (local KiCad y-down) a footprint's mating face / antenna points to.

    With keepout zones: from the body centre towards the first keepout zone. Otherwise: the
    courtyard side lying farthest from the centroid of the named electrical pads (the plug mouth
    of edge connectors sits opposite their solder pads).
    """
    ox0, oy0, ox1, oy1 = local_occupancy_bbox(fp)
    if fp.keepout_zones_mm:
        kx0, ky0, kx1, ky1 = fp.keepout_zones_mm[0]
        dx = (kx0 + kx1) / 2 - (ox0 + ox1) / 2
        dy = (ky0 + ky1) / 2 - (oy0 + oy1) / 2
        if abs(dx) >= abs(dy):
            return (1 if dx > 0 else -1, 0)
        return (0, 1 if dy > 0 else -1)
    pads = [p for p in fp.pads if p.number and p.pad_type != "np_thru_hole"] or fp.pads
    if pads:
        cx = sum(p.at_mm[0] for p in pads) / len(pads)
        cy = sum(p.at_mm[1] for p in pads) / len(pads)
    else:
        cx, cy = (ox0 + ox1) / 2, (oy0 + oy1) / 2
    reach = [((1, 0), ox1 - cx), ((-1, 0), cx - ox0), ((0, 1), oy1 - cy), ((0, -1), cy - oy0)]
    return max(reach, key=lambda item: item[1])[0]


def _board_facing(fp: FootprintGeometry, rotation_deg: float) -> tuple[int, int]:
    fx, fy = _local_facing(fp)
    bx, by = _local_vec_to_board(fx, fy, rotation_deg)
    return (round(bx), round(by))


def _rotation_facing(fp: FootprintGeometry, edge: Edge) -> float:
    for rot in (0.0, 90.0, 180.0, 270.0):
        if _board_facing(fp, rot) == _EDGE_NORMALS[edge]:
            return rot
    return 0.0  # unreachable: one quarter turn always matches an axis-aligned facing


def _rotation_flat_along(fp: FootprintGeometry, edge: Edge) -> float:
    """Lowest quarter turn whose occupancy runs at least as long along ``edge`` as across it."""
    for rot in (0.0, 90.0, 180.0, 270.0):
        x0, y0, x1, y1 = footprint_board_aabb(fp, 0.0, 0.0, rot)
        along, across = (y1 - y0, x1 - x0) if edge in ("rear", "front") else (x1 - x0, y1 - y0)
        if along >= across - _EPS:
            return rot
    return 0.0


def _clip(rect: Rect, length: float, width: float) -> Rect | None:
    x0, y0 = max(rect[0], 0.0), max(rect[1], 0.0)
    x1, y1 = min(rect[2], length), min(rect[3], width)
    if x1 - x0 <= _EPS or y1 - y0 <= _EPS:
        return None
    return (x0, y0, x1, y1)


# --------------------------------------------------------------------------- slots and edges


def _canonical_slot(slot: str) -> str:
    return _SLOT_ALIASES.get(slot, slot)


def _slot_edge(slot: str) -> Edge:
    canon = _canonical_slot(slot)
    return canon.split("_", 1)[0]  # type: ignore[return-value]


def _slot_third_span(slot: str, width: float) -> tuple[float, float] | None:
    """Y-span of a front/rear third (left third = high Y); ``None`` for side-edge slots."""
    canon = _canonical_slot(slot)
    if "_" not in canon:
        return None
    third = canon.split("_", 1)[1]
    index = {"right": 0, "center": 1, "left": 2}[third]
    return (index * width / 3.0, (index + 1) * width / 3.0)


def _edge_free_span(edge_len: float) -> tuple[float, float]:
    """Along-edge span between the corner-hole keepout squares."""
    margin = HOLE_INSET_MM + HOLE_KEEPOUT_RADIUS_MM
    return (margin, edge_len - margin)


@dataclass
class _EdgePart:
    group: str
    slot: str
    comp: ExpandedComponent
    spec: ComponentSpec
    fp: FootprintGeometry


@dataclass
class _Board:
    length: float
    width: float
    thickness: float


def _diag(code: str, message: str, field: str | None = None, suggestion: str | None = None,
          severity: Literal["error", "warning"] = "error") -> DiagnosticItem:
    return DiagnosticItem(code=code, severity=severity, message=message, field=field,
                          suggestion=suggestion)


def _collect_edge_parts(
    circuit: ExpandedCircuit,
    catalog: CatalogRepository,
    assignments: dict[str, str],
) -> tuple[dict[str, list[_EdgePart]], list[DiagnosticItem]]:
    by_key = {(c.block_id, c.local_ref): c for c in circuit.components}
    groups: dict[str, list[_EdgePart]] = {}
    warnings: list[DiagnosticItem] = []
    for group, keys in EDGE_GROUP_PARTS.items():
        parts: list[_EdgePart] = []
        for key in keys:
            comp = by_key.get(key)
            if comp is None:
                continue
            if group == "battery_conn" and comp.component_id not in BATTERY_CONNECTOR_IDS:
                continue
            spec = catalog.get_component(comp.component_id)
            parts.append(_EdgePart(group, assignments[group], comp, spec,
                                   catalog.get_footprint(spec.kicad_footprint_ref)))
        if len(parts) != len(keys):
            warnings.append(_diag(
                "EDGE_PART_MISSING",
                f"Edge group {group!r} expects {[k[1] for k in keys]} in the circuit but found "
                f"{[p.comp.local_ref for p in parts]}; missing parts are not edge-placed.",
                field="circuit", severity="warning",
            ))
        groups[group] = parts
    return groups, warnings


def _esp32_keepout_span(parts: list[_EdgePart], board: _Board) -> tuple[Edge, float, float] | None:
    """Along-edge span of the ESP32 antenna keepout once placed in its slot (for conflicts)."""
    if not parts or not parts[0].fp.keepout_zones_mm:
        return None
    part = parts[0]
    edge = _slot_edge(part.slot)
    if edge not in ("front", "rear"):
        return None
    rot = _rotation_facing(part.fp, edge)
    occ = footprint_board_aabb(part.fp, 0.0, 0.0, rot)
    zone = _rect_to_board(part.fp.keepout_zones_mm[0], 0.0, 0.0, rot)
    span = _slot_third_span(part.slot, board.width)
    assert span is not None
    lo, hi = _edge_free_span(board.width)
    half = (occ[3] - occ[1]) / 2
    centre = min(max((span[0] + span[1]) / 2, lo + half), hi - half)
    offset = centre - (occ[1] + occ[3]) / 2
    return edge, max(zone[1] + offset, 0.0), min(zone[3] + offset, board.width)


def _edge_conflicts(
    assignments: dict[str, str],
    groups: dict[str, list[_EdgePart]],
    board: _Board,
) -> list[DiagnosticItem]:
    messages: list[str] = []
    blocked: set[str] = set()
    slot_owner: dict[str, str] = {}
    bank_edges: dict[str, str] = {}
    for group in SERVO_GROUPS:
        slot = _canonical_slot(assignments[group])
        if slot not in ("left", "right"):
            messages.append(f"{group} must be on the left or right edge (got {assignments[group]!r}).")
        else:
            bank_edges[slot] = group
    for group, slot in assignments.items():
        canon = _canonical_slot(slot)
        if group not in SERVO_GROUPS and canon in bank_edges:
            messages.append(
                f"{group!r} is assigned to the {canon} edge, which holds the "
                f"{bank_edges[canon]!r} servo header bank."
            )
        elif canon in slot_owner:
            messages.append(
                f"Edge groups {slot_owner[canon]!r} and {group!r} both resolve to slot {canon!r}."
            )
        else:
            slot_owner[canon] = group
    antenna = _esp32_keepout_span(groups.get("esp32_antenna", []), board)
    if antenna is not None:
        edge, a0, a1 = antenna
        for slot in _CANONICAL_SLOTS:
            span = _slot_third_span(slot, board.width)
            if _slot_edge(slot) == edge and span and min(span[1], a1) - max(span[0], a0) > _EPS:
                blocked.add(slot)
        for group, slot in assignments.items():
            canon = _canonical_slot(slot)
            if group != "esp32_antenna" and canon in blocked:
                messages.append(
                    f"{group!r} slot {canon!r} intersects the ESP32 antenna keepout span "
                    f"Y=[{a0:.2f}, {a1:.2f}] mm on the {edge} edge."
                )
    if not messages:
        return []
    occupied = {_canonical_slot(s) for s in assignments.values()}
    free = [s for s in _CANONICAL_SLOTS if s not in occupied and s not in blocked]
    suggestion = (
        f"Free edge slots: {', '.join(free)}." if free else "No free edge slot remains."
    ) + " Servo banks stay on left/right; the antenna edge's keepout blocks its other slots."
    return [_diag("EDGE_CONFLICT", " ".join(messages), field="edge_assignments",
                  suggestion=suggestion)]


# --------------------------------------------------------------------------- placement


def _mounting_holes(board: _Board, drill_mm: float) -> list[MountingHole]:
    L, W, d = board.length, board.width, HOLE_INSET_MM
    corners = [("H1", d, d), ("H2", d, W - d), ("H3", L - d, W - d), ("H4", L - d, d)]
    return [
        MountingHole(id=i, x_mm=x, y_mm=y, drill_mm=drill_mm,
                     keepout_radius_mm=HOLE_KEEPOUT_RADIUS_MM)
        for i, x, y in corners
    ]


def _edge_rotation(part: _EdgePart, edge: Edge) -> float:
    direction = (part.spec.mating_keepout_mm or {}).get("direction")
    if part.fp.keepout_zones_mm or direction == "edge_outward":
        return _rotation_facing(part.fp, edge)
    return _rotation_flat_along(part.fp, edge)


def _flush_origin(fp: FootprintGeometry, rot: float, edge: Edge, along_centre: float,
                  board: _Board) -> tuple[float, float]:
    """Footprint origin putting the occupancy flush with ``edge``, centred at ``along_centre``."""
    x0, y0, x1, y1 = footprint_board_aabb(fp, 0.0, 0.0, rot)
    if edge in ("rear", "front"):
        ox = -x0 if edge == "rear" else board.length - x1
        return ox, along_centre - (y0 + y1) / 2
    oy = -y0 if edge == "right" else board.width - y1
    return along_centre - (x0 + x1) / 2, oy


def _pack_1d(widths: list[float], prefs: list[float], lo: float, hi: float
             ) -> tuple[list[float], float]:
    """Non-overlapping along-edge centres nearest ``prefs`` within ``[lo, hi]`` (input order kept
    sorted by preference). Returns centres and the overflow when the parts do not fit."""
    total = sum(widths)
    overflow = total - (hi - lo)
    if overflow > _EPS:
        start = (lo + hi) / 2 - total / 2
        centres = []
        for w in widths:
            centres.append(start + w / 2)
            start += w
        return centres, overflow
    starts = [min(max(p - w / 2, lo), hi - w) for p, w in zip(prefs, widths, strict=True)]
    for i in range(1, len(starts)):
        starts[i] = max(starts[i], starts[i - 1] + widths[i - 1])
    for i in range(len(starts) - 1, -1, -1):
        limit = hi if i == len(starts) - 1 else starts[i + 1]
        starts[i] = min(starts[i], limit - widths[i])
    return [s + w / 2 for s, w in zip(starts, widths, strict=True)], 0.0


def _placed(part: _EdgePart, x: float, y: float, rot: float, zone: str) -> PlacedComponent:
    c = part.comp
    return PlacedComponent(
        refdes=c.refdes, local_ref=c.local_ref, block_id=c.block_id, component_id=c.component_id,
        kicad_footprint_ref=part.spec.kicad_footprint_ref, value=c.value,
        procurement_ref=c.procurement_ref, x_mm=x, y_mm=y, rotation_deg=rot,
        courtyard_board_mm=footprint_board_aabb(part.fp, x, y, rot),
        height_mm=part.spec.courtyard_mm[2], zone=zone,
    )


def _place_point_edge(edge: Edge, parts: list[_EdgePart], board: _Board
                      ) -> tuple[list[PlacedComponent], list[DiagnosticItem]]:
    """Rear/front parts flush with ``edge``, packed along it near their slot-third centres."""
    items = []
    for part in parts:
        rot = _edge_rotation(part, edge)
        _, y0, _, y1 = footprint_board_aabb(part.fp, 0.0, 0.0, rot)
        span = _slot_third_span(part.slot, board.width)
        assert span is not None
        items.append(((span[0] + span[1]) / 2, y1 - y0, rot, part))
    items.sort(key=lambda it: it[0])
    lo, hi = _edge_free_span(board.width)
    centres, overflow = _pack_1d([it[1] for it in items], [it[0] for it in items], lo, hi)
    warnings: list[DiagnosticItem] = []
    if overflow > _EPS:
        need = sum(it[1] for it in items)
        warnings.append(_diag(
            "EDGE_PARTS_CROWDED",
            f"The {edge} edge parts ({', '.join(it[3].comp.local_ref for it in items)}) need "
            f"{need:.2f} mm along the edge but only {hi - lo:.2f} mm lies between the corner-hole "
            f"keepouts; they intrude {overflow:.2f} mm in total into the hole keepout squares.",
            field="edge_assignments", severity="warning",
            suggestion="Use a smaller connector (e.g. PH2.0 battery connector), move a part to a "
                       "free slot, or widen the board within the cavity.",
        ))
    placed = []
    for (_, _, rot, part), centre in zip(items, centres, strict=True):
        x, y = _flush_origin(part.fp, rot, edge, centre, board)
        placed.append(_placed(part, x, y, rot, f"edge:{_canonical_slot(part.slot)}"))
    return placed, warnings


def _place_servo_bank(edge: Edge, parts: list[_EdgePart], board: _Board) -> list[PlacedComponent]:
    """Spread a header bank along X over the middle 60 % of a side edge, index 0 front-most."""
    lo, hi = (f * board.length for f in SERVO_BANK_SPAN_FRACTION)
    pitch = (hi - lo) / max(len(parts), 1)
    placed = []
    for i, part in enumerate(parts):
        rot = _edge_rotation(part, edge)
        x, y = _flush_origin(part.fp, rot, edge, hi - pitch * (i + 0.5), board)
        placed.append(_placed(part, x, y, rot, f"edge:{edge}"))
    return placed


def _antenna_keepout(esp: PlacedComponent, fp: FootprintGeometry, board: _Board,
                     catalog: CatalogRepository) -> KeepoutZone2D | None:
    zone = _rect_to_board(fp.keepout_zones_mm[0], esp.x_mm, esp.y_mm, esp.rotation_deg)
    clipped = _clip(zone, board.length, board.width)
    if clipped is None:
        return None
    spec_mm = catalog.get_block(MCU_BLOCK_ID).parameters.get("antenna_keepout_mm", 15.0)
    return KeepoutZone2D(
        name="esp32_antenna",
        x_min_mm=clipped[0], y_min_mm=clipped[1], x_max_mm=clipped[2], y_max_mm=clipped[3],
        reason=(
            f"{fp.ref} footprint keepout zone (no copper, tracks, vias or footprints) clipped to "
            f"the board; covers the {spec_mm} x 6.0 mm antenna clearance; verify against the "
            "Espressif hardware design guidelines."
        ),
    )


def _place_edge_parts(
    groups: dict[str, list[_EdgePart]], board: _Board, catalog: CatalogRepository
) -> tuple[list[PlacedComponent], KeepoutZone2D | None, list[DiagnosticItem]]:
    placements: list[PlacedComponent] = []
    warnings: list[DiagnosticItem] = []
    by_edge: dict[Edge, list[_EdgePart]] = {}
    for group, parts in groups.items():
        if group in SERVO_GROUPS:
            continue
        for part in parts:
            by_edge.setdefault(_slot_edge(part.slot), []).append(part)
    for edge in ("rear", "front"):
        if by_edge.get(edge):
            placed, warn = _place_point_edge(edge, by_edge[edge], board)
            placements.extend(placed)
            warnings.extend(warn)
    for group in SERVO_GROUPS:
        parts = groups.get(group, [])
        if parts:
            placements.extend(_place_servo_bank(_slot_edge(parts[0].slot), parts, board))
    antenna: KeepoutZone2D | None = None
    esp_parts = groups.get("esp32_antenna", [])
    if esp_parts and esp_parts[0].fp.keepout_zones_mm:
        esp = next(p for p in placements if p.refdes == esp_parts[0].comp.refdes)
        antenna = _antenna_keepout(esp, esp_parts[0].fp, board, catalog)
    return placements, antenna, warnings


def _place_interior_parts(
    placements: list[PlacedComponent],
    circuit: ExpandedCircuit,
    catalog: CatalogRepository,
    board: _Board,
) -> tuple[list[PlacedComponent], list[DiagnosticItem]]:
    """Interior packing phase hook: non-edge components are not placed yet (added in Task 3)."""
    return placements, []


def _mating_keepouts(placements: list[PlacedComponent], catalog: CatalogRepository,
                     board: _Board) -> list[MatingKeepoutBox]:
    """Plug clearance boxes. ``plug_box_mm`` is ``[local x, local y, height]`` centred on the
    occupancy centre; ``+Z`` boxes rise from the top face, ``edge_outward`` boxes extend
    ``mating_travel_mm`` beyond the board edge the part faces."""
    boxes: list[MatingKeepoutBox] = []
    top = board.thickness
    for p in placements:
        spec = catalog.get_component(p.component_id)
        mk = spec.mating_keepout_mm or {}
        if "plug_box_mm" not in mk:
            continue
        fp = catalog.get_footprint(p.kicad_footprint_ref)
        bx, by, bh = (float(v) for v in mk["plug_box_mm"])
        ox0, oy0, ox1, oy1 = local_occupancy_bbox(fp)
        cx, cy = (ox0 + ox1) / 2, (oy0 + oy1) / 2
        r = _rect_to_board((cx - bx / 2, cy - by / 2, cx + bx / 2, cy + by / 2),
                           p.x_mm, p.y_mm, p.rotation_deg)
        direction = mk.get("direction", "+Z")
        if direction == "edge_outward":
            travel = float(mk.get("mating_travel_mm", 0.0))
            fx, fy = _board_facing(fp, p.rotation_deg)
            L, W = board.length, board.width
            if fx:
                xr = (L, L + travel) if fx > 0 else (-travel, 0.0)
                rect = (xr[0], r[1], xr[1], r[3])
            else:
                yr = (W, W + travel) if fy > 0 else (-travel, 0.0)
                rect = (r[0], yr[0], r[2], yr[1])
        else:
            direction, rect = "+Z", r
        boxes.append(MatingKeepoutBox(
            refdes=p.refdes, label=p.refdes,
            min_xyz_mm=(rect[0], rect[1], top), max_xyz_mm=(rect[2], rect[3], top + bh),
            direction=direction,
        ))
    return boxes


# --------------------------------------------------------------------------- entry point


def _banner(circuit: ExpandedCircuit | None, catalog: CatalogRepository) -> str:
    if circuit is not None:
        return _build_verification_banner(circuit.verification_statuses)
    statuses = {
        b["block_id"]: b["verification_status"] for b in catalog.query("block") if b["mandatory"]
    }
    return _build_verification_banner(statuses)


def solve_pcb_form(
    inp: PcbFormInput,
    kinematics: KinematicsPowerResult | None,
    circuit: ExpandedCircuit | None,
    catalog: CatalogRepository,
    circuit_stage_status: str = "valid",
) -> PcbFormResult:
    """Solve the board form. Never raises for user input; any error yields empty placements."""
    banner = _banner(circuit, catalog)

    def failed(errors: list[DiagnosticItem], length: float, width: float,
               cavity: tuple[float, float]) -> PcbFormResult:
        return PcbFormResult(
            board_length_mm=length, board_width_mm=width,
            board_thickness_mm=inp.board_thickness_mm, corner_radius_mm=inp.corner_radius_mm,
            target_layers=inp.target_layers, cavity_max_mm=cavity,
            verification_banner=banner, errors=errors,
        )

    upstream: list[DiagnosticItem] = []
    if kinematics is None:
        upstream.append(_diag("UPSTREAM_STAGE_INVALID",
                              "kinematics_power stage has no valid result; run it first.",
                              field="kinematics_power",
                              suggestion="Run kinematics_power_solve before pcb_form_solve."))
    if circuit is None or circuit_stage_status != "valid":
        upstream.append(_diag("UPSTREAM_STAGE_INVALID",
                              f"circuit stage is {'missing' if circuit is None else circuit_stage_status!r}; "
                              "the PCB is never laid out from an old netlist.",
                              field="circuit",
                              suggestion="Re-run circuit_compose until it is valid."))
    if upstream or kinematics is None or circuit is None:
        cavity0 = kinematics.body_envelope.pcb_cavity_max_mm if kinematics else (0.0, 0.0)
        return failed(upstream, inp.board_length_mm or 0.0, inp.board_width_mm or 0.0, cavity0)

    cavity = kinematics.body_envelope.pcb_cavity_max_mm
    length = inp.board_length_mm if inp.board_length_mm is not None else cavity[0]
    width = inp.board_width_mm if inp.board_width_mm is not None else cavity[1]
    errors: list[DiagnosticItem] = []
    for name, value, limit in (("board_length_mm", length, cavity[0]),
                               ("board_width_mm", width, cavity[1])):
        if value > limit + _EPS:
            errors.append(_diag("BOARD_EXCEEDS_CAVITY",
                                f"{name}={value:.2f} exceeds the body cavity maximum {limit:.2f} mm.",
                                field=name, suggestion=f"Use {name} <= {limit:.2f} or leave it unset."))
    unknown = sorted(set(inp.edge_assignments) - set(DEFAULT_EDGE_ASSIGNMENTS))
    if unknown:
        errors.append(_diag("INVALID_INPUT", f"Unknown edge_assignments keys: {unknown}.",
                            field="edge_assignments",
                            suggestion=f"Valid keys: {sorted(DEFAULT_EDGE_ASSIGNMENTS)}."))
    if errors:
        return failed(errors, length, width, cavity)

    board = _Board(length, width, inp.board_thickness_mm)
    assignments: dict[str, str] = {**DEFAULT_EDGE_ASSIGNMENTS, **inp.edge_assignments}
    groups, warnings = _collect_edge_parts(circuit, catalog, assignments)
    conflicts = _edge_conflicts(assignments, groups, board)
    if conflicts:
        result = failed(conflicts, length, width, cavity)
        result.warnings = warnings
        return result

    placements, antenna, edge_warnings = _place_edge_parts(groups, board, catalog)
    warnings.extend(edge_warnings)
    # ---- Interior packing phase (Task 3) plugs in here, after the edge phase. ----
    placements, interior_diags = _place_interior_parts(placements, circuit, catalog, board)
    interior_errors = [d for d in interior_diags if d.severity == "error"]
    warnings.extend(d for d in interior_diags if d.severity == "warning")
    if interior_errors:
        result = failed(interior_errors, length, width, cavity)
        result.warnings = warnings
        return result

    return PcbFormResult(
        board_length_mm=length, board_width_mm=width,
        board_thickness_mm=inp.board_thickness_mm, corner_radius_mm=inp.corner_radius_mm,
        target_layers=inp.target_layers, cavity_max_mm=cavity,
        mounting_holes=_mounting_holes(board, inp.mounting_hole_dia_mm),
        placements=placements, antenna_keepout=antenna,
        mating_keepouts=_mating_keepouts(placements, catalog, board),
        verification_banner=banner, warnings=warnings,
    )
