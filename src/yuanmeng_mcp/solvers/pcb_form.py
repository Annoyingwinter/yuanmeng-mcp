"""PCB form solver: board frame, guards, edge and interior placement, layout checks.

Board frame (see the M2 global constraints): ``X`` runs along the board length ``0..L`` with the
rear edge at ``X=0`` and the front edge at ``X=L``; ``Y`` runs along the width ``0..W`` with the
right edge at ``Y=0`` and the left edge at ``Y=W``; ``Z`` points up with the board's bottom face at
``Z=0``. Rotations are degrees counter-clockwise viewed from ``+Z``. Footprint-local points from
``.kicad_mod`` files are KiCad y-down, so a local point ``(px, py)`` becomes ``(px, -py)`` before it
is rotated and translated into the board frame.

Placement phases:
  1. edge phase (``_place_edge_parts``): rear/front edge parts and the ESP32 module at its
     antenna edge, then the 4 mounting holes (side inset 4.0 mm, end inset grown until the hole
     keepout square clears those parts and the antenna zone), then the servo header banks spread
     along the side edges between the rear and front hole keepout squares;
  2. interior phase (``_place_interior_parts``): servo buck parts inboard of their bank, the bulk
     output caps nearest their bank, the PCA9685 between the banks (rotation chosen by fewest
     LEDn-to-header ratsnest crossings), then every remaining part by block into free space.

Checks: courtyard overlaps (parts, hole keepout squares, antenna zone), out-of-board, the 4 mm
servo power corridors and the courtyard density ratio.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from functools import lru_cache
from typing import Literal

from pydantic import BaseModel, Field, field_validator

from yuanmeng_mcp.catalog.loader import CatalogRepository
from yuanmeng_mcp.kicad.footprint import _layer_points
from yuanmeng_mcp.kicad.sexpr import parse_sexpr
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
HOLE_KEEPOUT_RADIUS_MM = 2.8  # minimum keepout radius (M2.5 screw head, 2.7 mm drill)
HOLE_KEEPOUT_CLEARANCE_MM = 1.45  # keepout radius >= drill / 2 + this (2.7 mm drill -> 2.8)
HOLE_DRILL_MAX_MM = 4.0  # covers M3 clearance holes (3.2-3.4 mm)
HOLE_PLACEMENT_GAP_MM = 0.5  # extra clearance used when placing holes and banks (Ruling 6)

# Interior phase (servo buck / bulk cap / PCA9685), recognised by (block_id, local_ref).
SERVO_BUCK_BLOCK_ID = "buck_servo_dual_5v"
BANK_SIDE_SUFFIX: dict[str, str] = {"servo_headers_left": "L", "servo_headers_right": "R"}
BULK_CAP_LOCAL_REFS: dict[str, str] = {
    "servo_headers_left": "C_OUT_SOLID_L",
    "servo_headers_right": "C_OUT_SOLID_R",
}
PCA_LOCAL_REF = "U_PCA"
PCA_LED_PIN_RE = re.compile(r"LED\d+")
SMALL_NET_MAX_PINS = 8  # nets with more pins (rails, GND) do not attract parts in packing

CORRIDOR_MIN_WIDTH_MM = 4.0
CORRIDOR_RESERVE_MARGIN_MM = 0.1  # interior packing keeps this much more than the minimum free
OVERLAP_TOL_MM = 0.01
DENSITY_MIN_RATIO: dict[int, float] = {2: 2.0, 4: 1.5}
_MIN_FREE_MM = 1.0  # free rectangles thinner than this cannot hold any catalog footprint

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
    mounting_hole_dia_mm: float = Field(default=2.7, gt=0, le=HOLE_DRILL_MAX_MM, allow_inf_nan=False)
    target_layers: Literal[2, 4] = 2
    edge_assignments: dict[str, EdgeSlot] = Field(default_factory=dict)

    @field_validator("edge_assignments")
    @classmethod
    def _known_edge_groups(cls, value: dict[str, EdgeSlot]) -> dict[str, EdgeSlot]:
        unknown = sorted(set(value) - set(DEFAULT_EDGE_ASSIGNMENTS))
        if unknown:
            raise ValueError(
                f"unknown edge_assignments keys {unknown}; valid keys: {sorted(DEFAULT_EDGE_ASSIGNMENTS)}"
            )
        return value


def hole_keepout_radius(drill_mm: float) -> float:
    """Mounting-hole keepout radius: at least 2.8 mm, growing with the drill."""
    return round(max(HOLE_KEEPOUT_RADIUS_MM, drill_mm / 2 + HOLE_KEEPOUT_CLEARANCE_MM), 6)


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


def _overlap(a: Rect, b: Rect) -> float:
    """Smaller side of the intersection of two rectangles; ``<= 0`` means they are disjoint."""
    return min(min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1]))


def _centre(r: Rect) -> tuple[float, float]:
    return ((r[0] + r[2]) / 2, (r[1] + r[3]) / 2)


def _area(r: Rect) -> float:
    return (r[2] - r[0]) * (r[3] - r[1])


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


def _edge_clear_span(edge_len: float, keepout: float) -> tuple[float, float]:
    """Along-edge span that leaves corner holes at the 4.0 mm inset clear (keepout + gap)."""
    margin = HOLE_INSET_MM + keepout + HOLE_PLACEMENT_GAP_MM
    return (margin, edge_len - margin)


def _edge_outline_span(edge_len: float, corner_radius: float) -> tuple[float, float]:
    """Along-edge span between the rounded board corners."""
    if 2 * corner_radius >= edge_len:
        return (edge_len / 2, edge_len / 2)
    return (corner_radius, edge_len - corner_radius)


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
    corner_radius: float = 0.0
    hole_keepout: float = HOLE_KEEPOUT_RADIUS_MM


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
    lo, hi = _edge_clear_span(board.width, board.hole_keepout)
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


def _hole_square(h: MountingHole) -> Rect:
    r = h.keepout_radius_mm
    return (h.x_mm - r, h.y_mm - r, h.x_mm + r, h.y_mm + r)


def _mounting_holes(board: _Board, drill_mm: float, obstacles: list[Rect]) -> list[MountingHole]:
    """Corner holes (Ruling 6): 4.0 mm from their side edge; along X the inset starts at 4.0 and
    grows until the keepout square plus a 0.5 mm gap clears every ``obstacle`` (rear/front edge
    part occupancy and the antenna keepout). Rear holes move towards +X, front holes towards -X."""
    L, W, d = board.length, board.width, HOLE_INSET_MM
    reach = board.hole_keepout + HOLE_PLACEMENT_GAP_MM
    holes = []
    for hid, step, y in (("H1", 1, d), ("H2", 1, W - d), ("H3", -1, W - d), ("H4", -1, d)):
        x = d if step > 0 else L - d
        for _ in range(len(obstacles) + 1):
            sq = (x - reach, y - reach, x + reach, y + reach)
            hits = [o for o in obstacles if _overlap(sq, o) > _EPS]
            if not hits:
                break
            x = max(o[2] for o in hits) + reach if step > 0 else min(o[0] for o in hits) - reach
        x = min(max(x, d), max(L - d, d))
        holes.append(MountingHole(id=hid, x_mm=x, y_mm=y, drill_mm=drill_mm,
                                  keepout_radius_mm=board.hole_keepout))
    return holes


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


def _placed(part: _EdgePart | _Part, x: float, y: float, rot: float, zone: str
            ) -> PlacedComponent:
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
    widths = [it[1] for it in items]
    total = sum(widths)
    clo, chi = _edge_clear_span(board.width, board.hole_keepout)
    olo, ohi = _edge_outline_span(board.width, board.corner_radius)
    overflow = 0.0
    if total <= chi - clo + _EPS:
        # Everything fits between the 4.0 mm-inset corner holes: pack near the slot thirds.
        centres, _ = _pack_1d(widths, [it[0] for it in items], clo, chi)
    elif total <= ohi - olo + _EPS:
        # Contiguous row keeping the deeper end part clear of its corner hole; the hole at the
        # other end moves inboard along X instead (Ruling 6).
        depth = [footprint_board_aabb(it[3].fp, 0.0, 0.0, it[2]) for it in (items[0], items[-1])]
        first_deeper = depth[0][2] - depth[0][0] >= depth[1][2] - depth[1][0]
        start = min(max(clo if first_deeper else chi - total, olo), ohi - total)
        centres = []
        for w in widths:
            centres.append(start + w / 2)
            start += w
    else:
        centres, overflow = _pack_1d(widths, [it[0] for it in items], olo, ohi)
    warnings: list[DiagnosticItem] = []
    if overflow > _EPS:
        warnings.append(_diag(
            "EDGE_PARTS_CROWDED",
            f"The {edge} edge parts ({', '.join(it[3].comp.local_ref for it in items)}) need "
            f"{total:.2f} mm along the edge but only {ohi - olo:.2f} mm lies between the rounded "
            f"board corners; they overrun the outline by {overflow:.2f} mm in total.",
            field="edge_assignments", severity="warning",
            suggestion="Use a smaller connector (e.g. PH2.0 battery connector), move a part to a "
                       "free slot, or widen the board within the cavity.",
        ))
    placed = []
    for (_, _, rot, part), centre in zip(items, centres, strict=True):
        x, y = _flush_origin(part.fp, rot, edge, centre, board)
        placed.append(_placed(part, x, y, rot, f"edge:{_canonical_slot(part.slot)}"))
    return placed, warnings


def _place_servo_bank(edge: Edge, parts: list[_EdgePart], board: _Board,
                      span: tuple[float, float]) -> list[PlacedComponent]:
    """Spread a header bank at equal pitch along X over ``span`` (between the rear and front hole
    keepout squares, Ruling 6), index 0 front-most."""
    lo, hi = span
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
    groups: dict[str, list[_EdgePart]], board: _Board, catalog: CatalogRepository,
    drill_mm: float,
) -> tuple[list[PlacedComponent], KeepoutZone2D | None, list[MountingHole], list[DiagnosticItem]]:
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
    antenna: KeepoutZone2D | None = None
    esp_parts = groups.get("esp32_antenna", [])
    if esp_parts and esp_parts[0].fp.keepout_zones_mm:
        esp = next(p for p in placements if p.refdes == esp_parts[0].comp.refdes)
        antenna = _antenna_keepout(esp, esp_parts[0].fp, board, catalog)
    obstacles = [p.courtyard_board_mm for p in placements]
    if antenna is not None:
        obstacles.append(_zone_rect(antenna))
    holes = _mounting_holes(board, drill_mm, obstacles)
    reach = board.hole_keepout + HOLE_PLACEMENT_GAP_MM
    span = (max(h.x_mm for h in holes[:2]) + reach, min(h.x_mm for h in holes[2:]) - reach)
    for group in SERVO_GROUPS:
        parts = groups.get(group, [])
        if parts:
            edge = _slot_edge(parts[0].slot)
            bank_span = _bank_span(edge, parts, board, span, obstacles)
            placements.extend(_place_servo_bank(edge, parts, board, bank_span))
    return placements, antenna, holes, warnings


def _bank_span(edge: Edge, parts: list[_EdgePart], board: _Board, span: tuple[float, float],
               obstacles: list[Rect]) -> tuple[float, float]:
    """Shrink the bank's X span so the bank plus its inboard corridor band clears the rear/front
    edge parts (e.g. a module beside deep right-angle headers); ``span`` is the hole-to-hole span.
    If the shrunk span cannot hold the bank, ``span`` is kept and the corridor check reports it."""
    boxes = [footprint_board_aabb(p.fp, 0.0, 0.0, _edge_rotation(p, edge)) for p in parts]
    depth = max(b[3] - b[1] for b in boxes)
    reach = depth + CORRIDOR_MIN_WIDTH_MM + CORRIDOR_RESERVE_MARGIN_MM
    y0, y1 = (board.width - reach, board.width) if edge == "left" else (0.0, reach)
    lo, hi = span
    mid = (lo + hi) / 2
    for o in obstacles:
        if min(o[3], y1) - max(o[1], y0) <= _EPS or min(o[2], hi) - max(o[0], lo) <= _EPS:
            continue
        if (o[0] + o[2]) / 2 >= mid:
            hi = min(hi, o[0] - HOLE_PLACEMENT_GAP_MM)
        else:
            lo = max(lo, o[2] + HOLE_PLACEMENT_GAP_MM)
    if hi - lo < sum(b[2] - b[0] for b in boxes) - _EPS:
        return span
    return lo, hi


def _zone_rect(z: KeepoutZone2D) -> Rect:
    return (z.x_min_mm, z.y_min_mm, z.x_max_mm, z.y_max_mm)


# --------------------------------------------------------------------------- interior phase


class _Netlist:
    """Pin rows indexed by refdes and by net (pin numbers equal footprint pad numbers)."""

    def __init__(self, circuit: ExpandedCircuit) -> None:
        self.by_ref: dict[str, list] = {}
        self.by_net: dict[str, list] = {}
        for row in circuit.pin_rows:
            self.by_ref.setdefault(row.refdes, []).append(row)
            self.by_net.setdefault(row.net_name, []).append(row)
        self.gnd_nets = {n.name for n in circuit.nets if n.power_domain == "GND"}

    def small_net_neighbours(self, refdes: str) -> list[str]:
        """Refdes sharing a signal-sized net (<= SMALL_NET_MAX_PINS pins, not GND) with ``refdes``."""
        out: list[str] = []
        for row in self.by_ref.get(refdes, []):
            rows = self.by_net.get(row.net_name, [])
            if row.net_name in self.gnd_nets or len(rows) > SMALL_NET_MAX_PINS:
                continue
            out.extend(r.refdes for r in rows if r.refdes != refdes and r.refdes not in out)
        return out

    def rail_net(self, refs: list[str]) -> str | None:
        """The non-GND net every one of ``refs`` connects to (the servo bank's supply rail)."""
        common: set[str] | None = None
        for ref in refs:
            nets = {r.net_name for r in self.by_ref.get(ref, [])} - self.gnd_nets
            common = nets if common is None else common & nets
        if not common:
            return None
        # A bank's signal nets are per header, so exactly one shared non-GND net remains.
        return min(common)


def _pad_board_xy(fp: FootprintGeometry, pad_number: str, x: float, y: float, rot: float
                  ) -> tuple[float, float] | None:
    for pad in fp.pads:
        if pad.number == pad_number:
            bx, by = _local_vec_to_board(pad.at_mm[0], pad.at_mm[1], rot)
            return (x + bx, y + by)
    return None


def count_segment_crossings(segments: list[tuple[tuple[float, float], tuple[float, float]]]) -> int:
    """Number of segment pairs that properly cross (touching or shared endpoints do not count)."""

    def orient(a: tuple[float, float], b: tuple[float, float], c: tuple[float, float]) -> int:
        v = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        return 0 if abs(v) <= 1e-12 else (1 if v > 0 else -1)

    count = 0
    for i, (p1, q1) in enumerate(segments):
        for p2, q2 in segments[i + 1:]:
            o1, o2 = orient(p1, q1, p2), orient(p1, q1, q2)
            o3, o4 = orient(p2, q2, p1), orient(p2, q2, q1)
            if o1 * o2 < 0 and o3 * o4 < 0:
                count += 1
    return count


class _FreeSpace:
    """Maximal free rectangles of the board (MaxRects); any rectangle lying inside one of them
    clears every obstacle that has been occupied so far."""

    def __init__(self, bounds: Rect, obstacles: list[Rect]) -> None:
        self.free: list[Rect] = [bounds] if _area(bounds) > 0 else []
        for o in obstacles:
            self.occupy(o)

    def occupy(self, o: Rect) -> None:
        out: list[Rect] = []
        for f in self.free:
            if _overlap(f, o) <= _EPS:
                out.append(f)
                continue
            if o[0] > f[0]:
                out.append((f[0], f[1], o[0], f[3]))
            if o[2] < f[2]:
                out.append((o[2], f[1], f[2], f[3]))
            if o[1] > f[1]:
                out.append((f[0], f[1], f[2], o[1]))
            if o[3] < f[3]:
                out.append((f[0], o[3], f[2], f[3]))
        out = [r for r in dict.fromkeys(out)
               if r[2] - r[0] >= _MIN_FREE_MM and r[3] - r[1] >= _MIN_FREE_MM]
        self.free = [
            r for i, r in enumerate(out)
            if not any(j != i and q[0] <= r[0] and q[1] <= r[1] and q[2] >= r[2] and q[3] >= r[3]
                       for j, q in enumerate(out))
        ]

    def nearest(self, w: float, h: float, anchor: tuple[float, float]
                ) -> tuple[float, float, float] | None:
        """Lower-left corner of the free ``w`` x ``h`` spot whose centre is nearest ``anchor``."""
        best: tuple[float, float, float] | None = None
        ax, ay = anchor
        for f in self.free:
            if f[2] - f[0] < w - _EPS or f[3] - f[1] < h - _EPS:
                continue
            x0 = max(f[0], min(ax - w / 2, f[2] - w))
            y0 = max(f[1], min(ay - h / 2, f[3] - h))
            d2 = round((x0 + w / 2 - ax) ** 2 + (y0 + h / 2 - ay) ** 2, 9)
            if best is None or (d2, y0, x0) < (best[2], best[1], best[0]):
                best = (x0, y0, d2)
        return best


@dataclass
class _Part:
    comp: ExpandedComponent
    spec: ComponentSpec
    fp: FootprintGeometry

    @property
    def area(self) -> float:
        return _area(local_occupancy_bbox(self.fp))


def _place_at(part: _Part, x0: float, y0: float, rot: float, zone: str) -> PlacedComponent:
    """Place ``part`` so its occupancy AABB has lower-left corner ``(x0, y0)``."""
    ax0, ay0, _, _ = footprint_board_aabb(part.fp, 0.0, 0.0, rot)
    return _placed(part, x0 - ax0, y0 - ay0, rot, zone)


def _try_place(part: _Part, space: _FreeSpace, anchor: tuple[float, float], zone: str,
               rotations: tuple[float, ...] = (0.0, 90.0)) -> PlacedComponent | None:
    best: tuple[float, float, float, float] | None = None
    for rot in rotations:
        x0, y0, x1, y1 = footprint_board_aabb(part.fp, 0.0, 0.0, rot)
        spot = space.nearest(x1 - x0, y1 - y0, anchor)
        if spot is not None and (best is None or spot[2] < best[0] - _EPS):
            best = (spot[2], spot[0], spot[1], rot)
    if best is None:
        return None
    placed = _place_at(part, best[1], best[2], best[3], zone)
    space.occupy(placed.courtyard_board_mm)
    return placed


def _side_name(group: str) -> str:
    return "left" if group == "servo_headers_left" else "right"


def _bank_info(group: str, placements: list[PlacedComponent], groups: dict[str, list[_EdgePart]],
               board: _Board) -> tuple[Rect, Rect, tuple[float, float]] | None:
    """(bank AABB, corridor reservation strip, buck anchor) for a servo bank on a side edge.

    The corridor band is reserved inboard of the bank's inner courtyard edge: the header
    courtyards (and their GND/PWM pads) are the corridor's outer boundary, never corridor."""
    refs = {p.comp.refdes for p in groups.get(group, [])}
    boxes = [p.courtyard_board_mm for p in placements if p.refdes in refs]
    if not boxes:
        return None
    bank = (min(b[0] for b in boxes), min(b[1] for b in boxes),
            max(b[2] for b in boxes), max(b[3] for b in boxes))
    band = CORRIDOR_MIN_WIDTH_MM + CORRIDOR_RESERVE_MARGIN_MM
    mid_x = (bank[0] + bank[2]) / 2
    if _slot_edge(groups[group][0].slot) == "left":
        inner = bank[1] - band
        return bank, (bank[0], inner, bank[2], board.width), (mid_x, inner)
    inner = bank[3] + band
    return bank, (bank[0], 0.0, bank[2], inner), (mid_x, inner)


def _pca_segments(pca: _Part, x: float, y: float, rot: float, net: _Netlist,
                  bank_refs: set[str], placed: dict[str, PlacedComponent],
                  catalog: CatalogRepository) -> list[tuple[tuple[float, float], tuple[float, float]]]:
    """Straight lines from each PCA9685 ``LEDn`` pad to the servo header pin it drives, traced
    through the netlist (directly or through one two-terminal series part)."""
    segments = []
    for row in net.by_ref.get(pca.comp.refdes, []):
        if not PCA_LED_PIN_RE.fullmatch(row.pin_name):
            continue
        target = None
        frontier = [row.net_name]
        for depth in range(2):
            next_nets: list[str] = []
            for n in frontier:
                for r in net.by_net.get(n, []):
                    if r.refdes in bank_refs:
                        target = target or r
                    elif depth == 0 and r.refdes != pca.comp.refdes:
                        others = [o for o in net.by_ref.get(r.refdes, []) if o is not r]
                        if len(others) == 1:
                            next_nets.append(others[0].net_name)
            if target is not None:
                break
            frontier = next_nets
        if target is None or target.refdes not in placed:
            continue
        start = _pad_board_xy(pca.fp, row.pin_num, x, y, rot)
        hp = placed[target.refdes]
        end = _pad_board_xy(catalog.get_footprint(hp.kicad_footprint_ref), target.pin_num,
                            hp.x_mm, hp.y_mm, hp.rotation_deg)
        if start is not None and end is not None:
            segments.append((start, end))
    return segments


def _place_interior_parts(
    placements: list[PlacedComponent],
    holes: list[MountingHole],
    antenna: KeepoutZone2D | None,
    groups: dict[str, list[_EdgePart]],
    circuit: ExpandedCircuit,
    catalog: CatalogRepository,
    board: _Board,
) -> tuple[list[PlacedComponent], float, int, list[DiagnosticItem]]:
    """Interior phase. Returns ``(placements, pca9685_rotation_deg, ratsnest_crossings, diags)``.

    Order: (2) each bulk output cap nearest its bank, then (1) the rest of that servo buck
    inboard of the bank around it, (3) the PCA9685 between the banks, (4) every remaining part
    block by block (largest first). Every part goes to the free spot nearest its anchor; free space excludes placed parts,
    hole keepout squares, the antenna zone, the rounded corners and a corridor strip along each
    bank kept ``CORRIDOR_MIN_WIDTH_MM + CORRIDOR_RESERVE_MARGIN_MM`` wide.
    """
    L, W, r = board.length, board.width, board.corner_radius
    placed = {p.refdes: p for p in placements}
    pending = {c.refdes: _Part(c, spec, catalog.get_footprint(spec.kicad_footprint_ref))
               for c in circuit.components if c.refdes not in placed
               for spec in (catalog.get_component(c.component_id),)}
    obstacles = [p.courtyard_board_mm for p in placements]
    obstacles += [_hole_square(h) for h in holes]
    obstacles += [(0.0, 0.0, r, r), (L - r, 0.0, L, r), (0.0, W - r, r, W), (L - r, W - r, L, W)]
    if antenna is not None:
        obstacles.append(_zone_rect(antenna))
    banks = {g: info for g in SERVO_GROUPS
             if (info := _bank_info(g, placements, groups, board)) is not None}
    obstacles += [info[1] for info in banks.values()]
    space = _FreeSpace((0.0, 0.0, L, W), obstacles)
    unplaced: list[str] = []

    def put(part: _Part, anchor: tuple[float, float], zone: str,
            rotations: tuple[float, ...] = (0.0, 90.0)) -> PlacedComponent | None:
        pending.pop(part.comp.refdes, None)
        pc = _try_place(part, space, anchor, zone, rotations)
        if pc is None:
            unplaced.append(part.comp.refdes)
        else:
            placed[pc.refdes] = pc
        return pc

    def by_size(parts: list[_Part]) -> list[_Part]:
        return sorted(parts, key=lambda p: (-p.area, p.comp.refdes))

    # (1) + (2): per bank side, the bulk output cap takes the spot nearest its bank (against the
    # corridor strip at mid-bank) and the rest of that buck packs inboard around it. The cap goes
    # in first: packed after the buck it would land behind the buck, cut off from the corridor.
    for group, (_, _, anchor) in banks.items():
        suffix = re.compile(rf"_{BANK_SIDE_SUFFIX[group]}\d*$")
        side = [p for p in pending.values() if p.comp.block_id == SERVO_BUCK_BLOCK_ID
                and suffix.search(p.comp.local_ref)]
        cap = [p for p in side if p.comp.local_ref == BULK_CAP_LOCAL_REFS[group]]
        for part in cap:
            put(part, anchor, f"interior:bulk_cap_{_side_name(group)}")
        for part in by_size([p for p in side if p not in cap]):
            put(part, anchor, f"interior:servo_buck_{_side_name(group)}")

    # (3): PCA9685 centred between the banks, rotation with the fewest LEDn->header crossings.
    net = _Netlist(circuit)
    rotation, crossings = 0.0, 0
    pca = next((p for p in pending.values() if p.comp.block_id == SERVO_BLOCK_ID
                and p.comp.local_ref == PCA_LOCAL_REF), None)
    if pca is not None:
        bank_refs = {p.comp.refdes for g in SERVO_GROUPS for p in groups.get(g, [])}
        if banks:
            centres = [_centre(info[0]) for info in banks.values()]
            anchor = (sum(c[0] for c in centres) / len(centres),
                      sum(c[1] for c in centres) / len(centres))
        else:
            anchor = (L / 2, W / 2)
        best: tuple[int, float, PlacedComponent] | None = None
        for rot in (0.0, 90.0, 180.0, 270.0):
            x0, y0, x1, y1 = footprint_board_aabb(pca.fp, 0.0, 0.0, rot)
            spot = space.nearest(x1 - x0, y1 - y0, anchor)
            if spot is None:
                continue
            cand = _place_at(pca, spot[0], spot[1], rot, "interior:pca9685")
            n = count_segment_crossings(
                _pca_segments(pca, cand.x_mm, cand.y_mm, rot, net, bank_refs, placed, catalog))
            if best is None or n < best[0]:
                best = (n, rot, cand)
        pending.pop(pca.comp.refdes)
        if best is None:
            unplaced.append(pca.comp.refdes)
        else:
            crossings, rotation, pc = best
            space.occupy(pc.courtyard_board_mm)
            placed[pc.refdes] = pc

    # (4): remaining parts, block by block, each nearest its placed small-net neighbours.
    for block_id in [*circuit.block_ids, *sorted({p.comp.block_id for p in pending.values()})]:
        for part in by_size([p for p in pending.values() if p.comp.block_id == block_id]):
            put(part, _part_anchor(part, placed, net, board), f"interior:{block_id}")

    diags: list[DiagnosticItem] = []
    if unplaced:
        diags.append(_diag(
            "PCB_PACKING_FAILED",
            f"No free space on the {L:.2f} x {W:.2f} mm board for: {', '.join(unplaced)}.",
            field="board_length_mm",
            suggestion="Leave board_length_mm/board_width_mm unset (cavity maximum), use smaller "
                       "parts, or drop optional blocks.",
        ))
    order = {c.refdes: i for i, c in enumerate(circuit.components)}
    ordered = sorted(placed.values(), key=lambda p: order.get(p.refdes, len(order)))
    return ordered, rotation, crossings, diags


def _part_anchor(part: _Part, placed: dict[str, PlacedComponent], net: _Netlist,
                 board: _Board) -> tuple[float, float]:
    """Mean centre of placed small-net neighbours; else the centre of the block's largest placed
    part; else the board centre."""
    near = [_centre(placed[r].courtyard_board_mm) for r in net.small_net_neighbours(part.comp.refdes)
            if r in placed]
    if near:
        return (sum(c[0] for c in near) / len(near), sum(c[1] for c in near) / len(near))
    same = [p for p in placed.values() if p.block_id == part.comp.block_id]
    if same:
        big = max(same, key=lambda p: (_area(p.courtyard_board_mm), p.refdes))
        return _centre(big.courtyard_board_mm)
    return (board.length / 2, board.width / 2)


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


# --------------------------------------------------------------------------- checks


@lru_cache(maxsize=64)
def _fab_bbox(ref: str, source_text: str) -> Rect | None:
    """Local F.Fab (body outline) bbox of a footprint, or ``None`` when it draws none."""
    root = parse_sexpr(source_text)
    pts = _layer_points(root, "F.Fab")
    if not pts:
        return None
    return (min(p[0] for p in pts), min(p[1] for p in pts),
            max(p[0] for p in pts), max(p[1] for p in pts))


def _edge_overhang_allowance(fp: FootprintGeometry, spec: ComponentSpec, rot: float
                             ) -> dict[tuple[int, int], float]:
    """An ``edge_outward`` part may overhang the edge it faces by its courtyard depth beyond the
    body (F.Fab) on that side; every other part gets no allowance."""
    if (spec.mating_keepout_mm or {}).get("direction") != "edge_outward":
        return {}
    fab = _fab_bbox(fp.ref, fp.source_text)
    if fab is None:
        return {}
    occ = local_occupancy_bbox(fp)
    fx, fy = _local_facing(fp)
    depth = {(1, 0): occ[2] - fab[2], (-1, 0): fab[0] - occ[0],
             (0, 1): occ[3] - fab[3], (0, -1): fab[1] - occ[1]}[(fx, fy)]
    return {_board_facing(fp, rot): max(depth, 0.0)}


def _corner_violation(box: Rect, length: float, width: float, radius: float) -> bool:
    """True when the AABB pokes outside a rounded board corner of ``radius``."""
    if radius <= 0:
        return False
    for sx, sy in ((-1, -1), (1, -1), (-1, 1), (1, 1)):
        cx = radius if sx < 0 else length - radius  # arc centre of this corner
        cy = radius if sy < 0 else width - radius
        px = box[0] if sx < 0 else box[2]  # AABB corner nearest that board corner
        py = box[1] if sy < 0 else box[3]
        if (px - cx) * sx > 0 and (py - cy) * sy > 0 and                 math.hypot(px - cx, py - cy) > radius + OVERLAP_TOL_MM:
            return True
    return False


def check_courtyards(result: PcbFormResult, catalog: CatalogRepository) -> list[DiagnosticItem]:
    """``COURTYARD_OVERLAP`` for any two placement AABBs, an AABB and a hole keepout square, an
    AABB and the antenna zone (its own ESP32 module exempt) or a hole square and the antenna zone
    intersecting by more than ``OVERLAP_TOL_MM``; ``OUT_OF_BOARD`` for AABBs leaving the outline
    (rectangle with rounded corners; ``edge_outward`` parts may overhang the edge they face by
    their courtyard depth beyond the body)."""
    L, W = result.board_length_mm, result.board_width_mm
    hits: list[str] = []
    out: list[DiagnosticItem] = []
    places = result.placements
    for i, a in enumerate(places):
        for b in places[i + 1:]:
            if _overlap(a.courtyard_board_mm, b.courtyard_board_mm) > OVERLAP_TOL_MM:
                hits.append(f"{a.refdes}/{b.refdes}")
    zone = _zone_rect(result.antenna_keepout) if result.antenna_keepout else None
    for h in result.mounting_holes:
        sq = _hole_square(h)
        hits.extend(f"{p.refdes}/{h.id}" for p in places
                    if _overlap(p.courtyard_board_mm, sq) > OVERLAP_TOL_MM)
        if zone is not None and _overlap(sq, zone) > OVERLAP_TOL_MM:
            hits.append(f"{h.id}/antenna_keepout")
    if zone is not None:
        hits.extend(f"{p.refdes}/antenna_keepout" for p in places
                    if (p.block_id, p.local_ref) != (MCU_BLOCK_ID, ESP32_LOCAL_REF)
                    and _overlap(p.courtyard_board_mm, zone) > OVERLAP_TOL_MM)
    if hits:
        out.append(_diag(
            "COURTYARD_OVERLAP",
            f"{len(hits)} courtyard/keepout intersection(s) deeper than {OVERLAP_TOL_MM} mm: "
            + ", ".join(hits[:20]) + (" ..." if len(hits) > 20 else "") + ".",
            field="placements",
            suggestion="Leave the board size unset (cavity maximum) or move edge parts to free "
                       "slots.",
        ))
    outside: list[str] = []
    for p in places:
        spec = catalog.get_component(p.component_id)
        fp = catalog.get_footprint(p.kicad_footprint_ref)
        allow = _edge_overhang_allowance(fp, spec, p.rotation_deg)
        x0, y0, x1, y1 = p.courtyard_board_mm
        over = {(-1, 0): -x0, (1, 0): x1 - L, (0, -1): -y0, (0, 1): y1 - W}
        if any(v > allow.get(k, 0.0) + OVERLAP_TOL_MM for k, v in over.items()) or \
                _corner_violation(p.courtyard_board_mm, L, W, result.corner_radius_mm):
            outside.append(p.refdes)
    if outside:
        out.append(_diag(
            "OUT_OF_BOARD",
            f"Courtyards leave the {L:.2f} x {W:.2f} mm outline: {', '.join(outside)}.",
            field="placements",
            suggestion="Leave the board size unset (cavity maximum) or use smaller edge parts.",
        ))
    return out


def evaluate_power_corridors(
    result: PcbFormResult, circuit: ExpandedCircuit, catalog: CatalogRepository
) -> tuple[list[PowerCorridorReport], list[DiagnosticItem]]:
    """4 mm servo power corridor per bank.

    The current flows along the bank (X). The corridor runs from the bulk cap's centre X to the
    far end of its bank, and over the whole bank when the cap sits within the bank's X span (the
    current then flows both ways). Across it (Y) the clear width is measured from the bank's inner
    courtyard edge inward: the header courtyards are the corridor's outer boundary (their GND/PWM
    pads block a rail running along X), so none of the header depth counts as corridor. The width
    is the free space up to the nearest obstacle over that whole X range; an obstacle straddling
    the inner edge leaves no corridor. Obstacles are every placement except the rail's own path
    (the bank headers, the bulk cap and the inductor on the rail net), the hole keepout squares
    and the antenna zone.
    """
    net = _Netlist(circuit)
    by_key = {(p.block_id, p.local_ref): p for p in result.placements}
    comps = {c.refdes: c for c in circuit.components}
    W = result.board_width_mm
    reports: list[PowerCorridorReport] = []
    errors: list[DiagnosticItem] = []
    for group in SERVO_GROUPS:
        bank = [by_key[k] for k in EDGE_GROUP_PARTS[group] if k in by_key]
        cap = by_key.get((SERVO_BUCK_BLOCK_ID, BULK_CAP_LOCAL_REFS[group]))
        rail = net.rail_net([p.refdes for p in bank]) if bank else None
        if not bank or cap is None or rail is None:
            continue
        own = {p.refdes for p in bank} | {cap.refdes}
        own |= {r.refdes for r in net.by_net.get(rail, [])
                if r.refdes in comps and comps[r.refdes].category == "inductor"}
        cap_x = _centre(cap.courtyard_board_mm)[0]
        bx0 = min(p.courtyard_board_mm[0] for p in bank)
        bx1 = max(p.courtyard_board_mm[2] for p in bank)
        xa, xb = min(cap_x, bx0), max(cap_x, bx1)
        bank_left = sum(_centre(p.courtyard_board_mm)[1] for p in bank) / len(bank) > W / 2
        obstacles = [(p.refdes, p.courtyard_board_mm) for p in result.placements
                     if p.refdes not in own]
        obstacles += [(h.id, _hole_square(h)) for h in result.mounting_holes]
        if result.antenna_keepout is not None:
            obstacles.append(("antenna_keepout", _zone_rect(result.antenna_keepout)))
        bank_name = f"{bank[0].refdes}..{bank[-1].refdes} courtyard"
        if bank_left:  # bank on the left (high-Y) edge: corridor grows towards -Y
            hi, hi_by = min(p.courtyard_board_mm[1] for p in bank), bank_name
            lo, lo_by = 0.0, "board edge"
        else:  # bank on the right (low-Y) edge: corridor grows towards +Y
            lo, lo_by = max(p.courtyard_board_mm[3] for p in bank), bank_name
            hi, hi_by = W, "board edge"
        inner = hi if bank_left else lo
        for name, o in obstacles:
            if min(o[2], xb) - max(o[0], xa) <= _EPS:
                continue
            if o[1] < inner - _EPS and o[3] > inner + _EPS:
                # Straddles the bank's inner edge: no corridor at all.
                lo, hi, lo_by, hi_by = inner, inner, name, name
                break
            if bank_left and o[3] <= inner + _EPS and o[3] > lo:
                lo, lo_by = o[3], name
            elif not bank_left and o[1] >= inner - _EPS and o[1] < hi:
                hi, hi_by = o[1], name
        width = hi - lo
        passed = width >= CORRIDOR_MIN_WIDTH_MM
        reports.append(PowerCorridorReport(rail_net=rail, min_width_mm=width, passed=passed,
                                           corridor_rect_mm=(xa, lo, xb, hi)))
        if not passed:
            errors.append(_diag(
                "POWER_CORRIDOR_BLOCKED",
                f"{rail} corridor from {cap.refdes} to the far end of its bank is only "
                f"{width:.2f} mm wide (need {CORRIDOR_MIN_WIDTH_MM} mm) over X=[{xa:.2f}, "
                f"{xb:.2f}]; limited by {lo_by} and {hi_by}.",
                field="placements",
                suggestion="Leave the board size unset (cavity maximum) or move parts out of the "
                           "strip between the bulk cap and the header bank.",
            ))
    return reports, errors


def _density(length: float, width: float, layers: int, circuit: ExpandedCircuit,
             catalog: CatalogRepository) -> tuple[float, list[DiagnosticItem]]:
    """``board area / sum of courtyard (occupancy) AABB areas`` over every circuit component."""
    total = sum(
        _area(local_occupancy_bbox(catalog.get_footprint(
            catalog.get_component(c.component_id).kicad_footprint_ref)))
        for c in circuit.components
    )
    ratio = length * width / total if total > 0 else 0.0
    limit = DENSITY_MIN_RATIO.get(layers, 2.0)
    if total <= 0 or ratio >= limit:
        return ratio, []
    hint = ("Switch to target_layers=4 or enlarge the board within the cavity."
            if layers == 2 else "Enlarge the board within the cavity or drop optional blocks.")
    return ratio, [_diag(
        "PCB_DENSITY_HIGH",
        f"Board area / courtyard area = {ratio:.2f} is below {limit} for a {layers}-layer board; "
        "routing will be very tight.",
        field="target_layers", severity="warning", suggestion=hint,
    )]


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
               cavity: tuple[float, float], **extra: object) -> PcbFormResult:
        return PcbFormResult(
            board_length_mm=length, board_width_mm=width,
            board_thickness_mm=inp.board_thickness_mm, corner_radius_mm=inp.corner_radius_mm,
            target_layers=inp.target_layers, cavity_max_mm=cavity,
            verification_banner=banner, errors=errors, **extra,  # type: ignore[arg-type]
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
    if errors:
        return failed(errors, length, width, cavity)

    board = _Board(length, width, inp.board_thickness_mm, inp.corner_radius_mm,
                   hole_keepout_radius(inp.mounting_hole_dia_mm))
    assignments: dict[str, str] = {**DEFAULT_EDGE_ASSIGNMENTS, **inp.edge_assignments}
    groups, warnings = _collect_edge_parts(circuit, catalog, assignments)
    conflicts = _edge_conflicts(assignments, groups, board)
    if conflicts:
        result = failed(conflicts, length, width, cavity)
        result.warnings = warnings
        return result

    # Board size: unset dimensions already default to the cavity maximum, so there is nothing
    # left to grow when packing fails; PCB_PACKING_FAILED is reported directly.
    ratio, density_warnings = _density(length, width, inp.target_layers, circuit, catalog)
    placements, antenna, holes, edge_warnings = _place_edge_parts(
        groups, board, catalog, inp.mounting_hole_dia_mm)
    warnings.extend(edge_warnings)
    placements, rotation, crossings, interior_diags = _place_interior_parts(
        placements, holes, antenna, groups, circuit, catalog, board)
    warnings.extend(d for d in interior_diags if d.severity == "warning")
    warnings.extend(density_warnings)
    result = PcbFormResult(
        board_length_mm=length, board_width_mm=width,
        board_thickness_mm=inp.board_thickness_mm, corner_radius_mm=inp.corner_radius_mm,
        target_layers=inp.target_layers, cavity_max_mm=cavity,
        mounting_holes=holes, placements=placements, antenna_keepout=antenna,
        mating_keepouts=_mating_keepouts(placements, catalog, board),
        pca9685_rotation_deg=rotation, ratsnest_crossings=crossings,
        courtyard_area_ratio=ratio, verification_banner=banner, warnings=warnings,
    )
    corridors, corridor_errors = evaluate_power_corridors(result, circuit, catalog)
    result.power_corridors = corridors
    errors = [d for d in interior_diags if d.severity == "error"]
    errors += check_courtyards(result, catalog) + corridor_errors
    if errors:
        return failed(errors, length, width, cavity, warnings=warnings,
                      power_corridors=corridors, courtyard_area_ratio=ratio)
    return result
