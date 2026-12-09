"""Pure-Python KiCad 8 ``.kicad_pcb`` exporter and structural validator.

The board embeds the vendored KiCad 8.0.9 footprints (``FootprintGeometry.source_text``)
re-serialised through :mod:`yuanmeng_mcp.kicad.sexpr`. Coordinates follow the global
board-frame mapping ``kicad_x = 100 + x_mm`` and ``kicad_y = 100 + (W - y_mm)``.

KiCad board-file conventions applied here:

* footprint graphics (``fp_*``), pads and properties keep footprint-relative x/y;
* pad and property ``(at x y angle)`` angles are absolute (local angle + footprint rotation);
  a pad angle of 0 is omitted (as KiCad writes it), a property always carries its angle;
* footprint-level ``zone`` polygons are stored in absolute board coordinates;
* every element gets a deterministic ``uuid5(NAMESPACE_URL, "yuanmeng:" + path)``.

v1 limitation: no ``.kicad_sch`` is produced, so there is no schematic back-annotation.
"""

from __future__ import annotations

import math
import uuid
from pathlib import Path
from typing import TYPE_CHECKING

from yuanmeng_mcp.kicad.sexpr import QuotedStr, SExpr, dump_sexpr, parse_sexpr

if TYPE_CHECKING:
    from yuanmeng_mcp.catalog.loader import CatalogRepository
    from yuanmeng_mcp.solvers.erc import ExpandedCircuit
    from yuanmeng_mcp.solvers.pcb_form import (
        MountingHole,
        PcbFormResult,
        PlacedComponent,
    )

KICAD_ORIGIN_MM = 100.0
KICAD_PCB_VERSION = "20240108"
GENERATOR = "yuanmeng_mcp"
GENERATOR_VERSION = "0.2"
MOUNTING_HOLE_FOOTPRINT = "MountingHole:MountingHole_2.7mm_M2.5"
EDGE_TOLERANCE_MM = 0.001

# Fixed disclosure carried inside the board file itself (shown on the KiCad / EasyEDA sheet).
TITLE_BLOCK_TITLE = "yuanmeng_mcp quadruped desk-pet main board (v1 placement export)"
TITLE_BLOCK_COMMENTS = (
    "vendor_ref_pending_ee_review: reference circuit blocks are unverified; have an electronics "
    "engineer review before fabrication.",
    "No .kicad_sch exported: no schematic back-annotation; placement and ratsnest only, no traces.",
)

# Pin-row net names that mean "no copper net on this pad".
_NO_NET_NAMES = frozenset({"", "UNCONNECTED"})
_DROPPED_TAGS = frozenset({"version", "generator", "generator_version", "layer"})
_UUID_TAGS = frozenset(
    {"property", "fp_line", "fp_rect", "fp_circle", "fp_arc", "fp_poly", "fp_curve", "fp_text", "pad", "zone"}
)
_EDGE_STROKE: list[SExpr] = ["stroke", ["width", "0.05"], ["type", "default"]]

_STANDARD_LAYERS: list[tuple[int, str, str, str | None]] = [
    (32, "B.Adhes", "user", "B.Adhesive"),
    (33, "F.Adhes", "user", "F.Adhesive"),
    (34, "B.Paste", "user", None),
    (35, "F.Paste", "user", None),
    (36, "B.SilkS", "user", "B.Silkscreen"),
    (37, "F.SilkS", "user", "F.Silkscreen"),
    (38, "B.Mask", "user", None),
    (39, "F.Mask", "user", None),
    (40, "Dwgs.User", "user", "User.Drawings"),
    (41, "Cmts.User", "user", "User.Comments"),
    (42, "Eco1.User", "user", "User.Eco1"),
    (43, "Eco2.User", "user", "User.Eco2"),
    (44, "Edge.Cuts", "user", None),
    (45, "Margin", "user", None),
    (46, "B.CrtYd", "user", "B.Courtyard"),
    (47, "F.CrtYd", "user", "F.Courtyard"),
    (48, "B.Fab", "user", None),
    (49, "F.Fab", "user", None),
]


# --------------------------------------------------------------------------- helpers


def _q(text: str) -> QuotedStr:
    return QuotedStr(text)


def _uuid(path: str) -> QuotedStr:
    return QuotedStr(str(uuid.uuid5(uuid.NAMESPACE_URL, "yuanmeng:" + path)))


def _num(value: float) -> str:
    """Deterministic millimetre/degree formatting: at most 6 decimals, no trailing zeros, no -0."""
    text = f"{round(float(value), 6):.6f}".rstrip("0").rstrip(".")
    return "0" if text in ("", "-0") else text


def _norm_angle(deg: float) -> float:
    a = round(float(deg) % 360.0, 6)
    return 0.0 if a >= 360.0 else a


def _children(node: SExpr, tag: str) -> list[list[SExpr]]:
    if not isinstance(node, list):
        return []
    return [c for c in node if isinstance(c, list) and c and c[0] == tag]


def _child(node: SExpr, tag: str) -> list[SExpr] | None:
    found = _children(node, tag)
    return found[0] if found else None


def _to_kicad(x_mm: float, y_mm: float, board_width_mm: float) -> tuple[float, float]:
    return KICAD_ORIGIN_MM + x_mm, KICAD_ORIGIN_MM + (board_width_mm - y_mm)


def _local_to_board_kicad(lx: float, ly: float, kx: float, ky: float, rot_deg: float) -> tuple[float, float]:
    """Footprint-local KiCad point (y-down) to absolute KiCad board coordinates."""
    a = math.radians(rot_deg)
    c, s = math.cos(a), math.sin(a)
    return kx + lx * c + ly * s, ky - lx * s + ly * c


def _effects(size: float = 1.0, thickness: float = 0.15) -> list[SExpr]:
    return ["effects", ["font", ["size", _num(size), _num(size)], ["thickness", _num(thickness)]]]


def _set_uuid(node: list[SExpr], path: str) -> None:
    """Replace every ``(uuid ...)`` under ``node`` deterministically; add one to uuid-bearing items."""
    has_direct = False
    for j, child in enumerate(node):
        if not isinstance(child, list) or not child:
            continue
        if child[0] == "uuid":
            node[j] = ["uuid", _uuid(path)]
            has_direct = True
        else:
            _set_uuid_nested(child, f"{path}/{j}")
    if not has_direct and node and node[0] in _UUID_TAGS:
        node.append(["uuid", _uuid(path)])


def _set_uuid_nested(node: list[SExpr], path: str) -> None:
    for j, child in enumerate(node):
        if not isinstance(child, list) or not child:
            continue
        if child[0] == "uuid":
            node[j] = ["uuid", _uuid(path)]
        else:
            _set_uuid_nested(child, f"{path}/{j}")


def _with_absolute_angle(at: list[SExpr], rot_deg: float, always: bool) -> list[SExpr]:
    local = float(at[3]) if len(at) > 3 else 0.0  # type: ignore[arg-type]
    angle = _norm_angle(local + rot_deg)
    out: list[SExpr] = ["at", at[1], at[2]]
    if always or angle != 0.0:
        out.append(_num(angle))
    out.extend(at[4:])  # e.g. a trailing "unlocked" flag
    return out


def _absolutise_zone(zone: list[SExpr], kx: float, ky: float, rot_deg: float) -> None:
    """Footprint-level zone polygons live in absolute board coordinates in a .kicad_pcb."""

    def xy(node: list[SExpr]) -> list[SExpr]:
        bx, by = _local_to_board_kicad(float(node[1]), float(node[2]), kx, ky, rot_deg)  # type: ignore[arg-type]
        return [node[0], _num(bx), _num(by)]

    for tag in ("polygon", "filled_polygon"):
        for poly in _children(zone, tag):
            pts = _child(poly, "pts")
            if pts is None:
                continue
            for j, p in enumerate(pts):
                if not isinstance(p, list) or not p:
                    continue
                if p[0] == "xy":
                    pts[j] = xy(p)
                elif p[0] == "arc":
                    for k, sub in enumerate(p):
                        if isinstance(sub, list) and sub and sub[0] in ("start", "mid", "end"):
                            p[k] = xy(sub)


# --------------------------------------------------------------------------- board parts


def _layers(target_layers: int) -> list[SExpr]:
    out: list[SExpr] = ["layers", ["0", _q("F.Cu"), "signal"]]
    if target_layers == 4:
        out.append(["1", _q("In1.Cu"), "signal"])
        out.append(["2", _q("In2.Cu"), "signal"])
    out.append(["31", _q("B.Cu"), "signal"])
    for idx, name, kind, user_name in _STANDARD_LAYERS:
        entry: list[SExpr] = [str(idx), _q(name), kind]
        if user_name is not None:
            entry.append(_q(user_name))
        out.append(entry)
    return out


def _edge_cuts(length: float, width: float, radius: float) -> list[list[SExpr]]:
    x0, y0 = KICAD_ORIGIN_MM, KICAD_ORIGIN_MM
    x1, y1 = x0 + length, y0 + width
    items: list[list[SExpr]] = []

    def line(a: tuple[float, float], b: tuple[float, float]) -> None:
        if math.dist(a, b) <= 1e-9:
            return
        items.append(
            [
                "gr_line",
                ["start", _num(a[0]), _num(a[1])],
                ["end", _num(b[0]), _num(b[1])],
                list(_EDGE_STROKE),
                ["layer", _q("Edge.Cuts")],
                ["uuid", _uuid(f"edge/{len(items)}")],
            ]
        )

    def arc(start: tuple[float, float], centre: tuple[float, float], dx: float, dy: float,
            end: tuple[float, float]) -> None:
        k = radius / math.sqrt(2.0)
        mid = (centre[0] + dx * k, centre[1] + dy * k)
        items.append(
            [
                "gr_arc",
                ["start", _num(start[0]), _num(start[1])],
                ["mid", _num(mid[0]), _num(mid[1])],
                ["end", _num(end[0]), _num(end[1])],
                list(_EDGE_STROKE),
                ["layer", _q("Edge.Cuts")],
                ["uuid", _uuid(f"edge/{len(items)}")],
            ]
        )

    r = radius
    if r <= 0:
        corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        for i in range(4):
            line(corners[i], corners[(i + 1) % 4])
        return items
    line((x0 + r, y0), (x1 - r, y0))
    arc((x1 - r, y0), (x1 - r, y0 + r), 1, -1, (x1, y0 + r))
    line((x1, y0 + r), (x1, y1 - r))
    arc((x1, y1 - r), (x1 - r, y1 - r), 1, 1, (x1 - r, y1))
    line((x1 - r, y1), (x0 + r, y1))
    arc((x0 + r, y1), (x0 + r, y1 - r), -1, 1, (x0, y1 - r))
    line((x0, y1 - r), (x0, y0 + r))
    arc((x0, y0 + r), (x0 + r, y0 + r), -1, -1, (x0 + r, y0))
    return items


def _mounting_hole(hole: MountingHole, board_width_mm: float) -> list[SExpr]:
    """Our own minimal NPTH footprint (the KiCad MountingHole library is not vendored)."""
    kx, ky = _to_kicad(hole.x_mm, hole.y_mm, board_width_mm)
    path = f"hole/{hole.id}"
    d = _num(hole.drill_mm)
    r = hole.keepout_radius_mm
    return [
        "footprint",
        _q(MOUNTING_HOLE_FOOTPRINT),
        ["layer", _q("F.Cu")],
        ["uuid", _uuid(path)],
        ["at", _num(kx), _num(ky)],
        ["descr", _q("M2.5 mounting hole (NPTH), synthesised by yuanmeng_mcp")],
        [
            "property", _q("Reference"), _q(hole.id),
            ["at", "0", _num(-(r + 1.0)), "0"],
            ["layer", _q("F.SilkS")],
            ["uuid", _uuid(f"{path}/property/Reference")],
            _effects(),
        ],
        [
            "property", _q("Value"), _q("MountingHole_2.7mm_M2.5"),
            ["at", "0", _num(r + 1.0), "0"],
            ["layer", _q("F.Fab")],
            ["uuid", _uuid(f"{path}/property/Value")],
            _effects(),
        ],
        ["attr", "exclude_from_pos_files", "exclude_from_bom"],
        [
            "fp_circle",
            ["center", "0", "0"],
            ["end", _num(r), "0"],
            ["stroke", ["width", "0.05"], ["type", "solid"]],
            ["fill", "none"],
            ["layer", _q("F.CrtYd")],
            ["uuid", _uuid(f"{path}/fp_circle/0")],
        ],
        [
            "pad", _q(""), "np_thru_hole", "circle",
            ["at", "0", "0"],
            ["size", d, d],
            ["drill", d],
            ["layers", _q("*.Cu"), _q("*.Mask")],
            ["uuid", _uuid(f"{path}/pad/0")],
        ],
    ]


def _component_footprint(
    placement: PlacedComponent,
    source_text: str,
    board_width_mm: float,
    net_index: dict[str, int],
    pad_nets: dict[tuple[str, str], str],
) -> list[SExpr]:
    src = parse_sexpr(source_text)
    if not isinstance(src, list) or not src or src[0] != "footprint":
        raise ValueError(f"{placement.kicad_footprint_ref}: not a KiCad footprint")
    refdes = placement.refdes
    rot = _norm_angle(placement.rotation_deg)
    kx, ky = _to_kicad(placement.x_mm, placement.y_mm, board_width_mm)
    path = f"fp/{refdes}"
    at: list[SExpr] = ["at", _num(kx), _num(ky)]
    if rot != 0.0:
        at.append(_num(rot))
    out: list[SExpr] = ["footprint", _q(placement.kicad_footprint_ref), ["layer", _q("F.Cu")],
                        ["uuid", _uuid(path)], at]

    counters: dict[str, int] = {}
    last_property_pos: int | None = None
    for child in src[2:]:
        if not isinstance(child, list) or not child:
            out.append(child)
            continue
        tag = str(child[0])
        if tag in _DROPPED_TAGS or tag == "uuid":
            continue
        if tag == "fp_text" and len(child) > 1 and child[1] == "user":
            continue
        idx = counters.get(tag, 0)
        counters[tag] = idx + 1
        if tag == "property":
            name = str(child[1])
            if name == "Reference":
                child[2] = _q(refdes)
            elif name == "Value":
                child[2] = _q(placement.value)
            elif name == "LCSC":
                continue  # replaced by ours below
            node_at = _child(child, "at")
            if node_at is not None:
                child[child.index(node_at)] = _with_absolute_angle(node_at, rot, always=True)
            _set_uuid(child, f"{path}/property/{name}")
            out.append(child)
            last_property_pos = len(out)
            continue
        if tag == "pad":
            node_at = _child(child, "at")
            if node_at is not None:
                child[child.index(node_at)] = _with_absolute_angle(node_at, rot, always=False)
            number = str(child[1])
            pad_type = str(child[2])
            net = pad_nets.get((refdes, number)) if number and pad_type != "np_thru_hole" else None
            if net is not None:
                net_node: list[SExpr] = ["net", str(net_index[net]), _q(net)]
                uuid_pos = next(
                    (j for j, c in enumerate(child) if isinstance(c, list) and c and c[0] == "uuid"), None
                )
                if uuid_pos is None:
                    child.append(net_node)
                else:
                    child.insert(uuid_pos, net_node)
            _set_uuid(child, f"{path}/pad/{idx}")
            out.append(child)
            continue
        if tag == "zone":
            _absolutise_zone(child, kx, ky, rot)
        _set_uuid(child, f"{path}/{tag}/{idx}")
        out.append(child)

    lcsc: list[SExpr] = [
        "property", _q("LCSC"), _q(placement.procurement_ref),
        ["at", "0", "0", _num(rot)],
        ["layer", _q("F.Fab")],
        ["hide", "yes"],
        ["uuid", _uuid(f"{path}/property/LCSC")],
        _effects(),
    ]
    out.insert(last_property_pos if last_property_pos is not None else 5, lcsc)
    return out


# --------------------------------------------------------------------------- public API


def _nets_and_pad_map(circuit: ExpandedCircuit) -> tuple[list[str], dict[tuple[str, str], str]]:
    names = sorted({n.name for n in circuit.nets} - _NO_NET_NAMES)
    declared = set(names)
    pad_nets: dict[tuple[str, str], str] = {}
    for row in circuit.pin_rows:
        net = (row.net_name or "").strip()
        if net in _NO_NET_NAMES:
            continue
        if net not in declared:
            raise ValueError(f"pin {row.refdes}.{row.pin_num} references undeclared net {net!r}")
        pad_nets[(row.refdes, row.pin_num)] = net
    return names, pad_nets


def build_kicad_pcb_text(pcb: PcbFormResult, circuit: ExpandedCircuit, catalog: CatalogRepository) -> str:
    """Serialise the solved board as KiCad 8 ``.kicad_pcb`` text (deterministic)."""
    nets, pad_nets = _nets_and_pad_map(circuit)
    net_index = {name: i for i, name in enumerate(nets, start=1)}
    W = pcb.board_width_mm

    root: list[SExpr] = [
        "kicad_pcb",
        ["version", KICAD_PCB_VERSION],
        ["generator", _q(GENERATOR)],
        ["generator_version", _q(GENERATOR_VERSION)],
        ["general", ["thickness", _num(pcb.board_thickness_mm)], ["legacy_teardrops", "no"]],
        ["paper", _q("A4")],
        [
            "title_block",
            ["title", _q(TITLE_BLOCK_TITLE)],
            *(["comment", str(i), _q(text)] for i, text in enumerate(TITLE_BLOCK_COMMENTS, start=1)),
        ],
        _layers(pcb.target_layers),
        ["setup", ["pad_to_mask_clearance", "0"], ["allow_soldermask_bridges_in_footprints", "no"]],
        ["net", "0", _q("")],
    ]
    root.extend(["net", str(i), _q(name)] for name, i in net_index.items())
    for placement in pcb.placements:
        source = catalog.get_footprint(placement.kicad_footprint_ref).source_text
        root.append(_component_footprint(placement, source, W, net_index, pad_nets))
    for hole in pcb.mounting_holes:
        root.append(_mounting_hole(hole, W))
    root.extend(_edge_cuts(pcb.board_length_mm, W, pcb.corner_radius_mm))
    return dump_sexpr(root) + "\n"


def export_kicad_pcb(
    pcb: PcbFormResult, circuit: ExpandedCircuit, catalog: CatalogRepository, output_path: Path
) -> Path:
    """Write the board to ``output_path`` (UTF-8, LF line endings) and return the path."""
    text = build_kicad_pcb_text(pcb, circuit, catalog)
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(text, encoding="utf-8", newline="\n")
    return output_path


# --------------------------------------------------------------------------- validator


def _xy_of(node: list[SExpr] | None) -> tuple[float, float] | None:
    if node is None or len(node) < 3:
        return None
    try:
        return float(node[1]), float(node[2])  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return None


def _layer_of(node: list[SExpr]) -> str | None:
    layer = _child(node, "layer")
    return str(layer[1]) if layer is not None and len(layer) > 1 else None


def _check_outline(root: list[SExpr]) -> list[str]:
    segments: list[tuple[tuple[float, float], tuple[float, float]]] = []
    for tag in ("gr_line", "gr_arc"):
        for item in _children(root, tag):
            if _layer_of(item) != "Edge.Cuts":
                continue
            a, b = _xy_of(_child(item, "start")), _xy_of(_child(item, "end"))
            if a is None or b is None:
                return [f"Edge.Cuts {tag} lacks start/end coordinates"]
            segments.append((a, b))
    if len(segments) < 2:
        return ["Edge.Cuts outline is missing or has fewer than 2 segments"]

    vertices: list[tuple[float, float]] = []

    def vid(p: tuple[float, float]) -> int:
        for i, v in enumerate(vertices):
            if math.dist(p, v) <= EDGE_TOLERANCE_MM:
                return i
        vertices.append(p)
        return len(vertices) - 1

    adjacency: dict[int, list[int]] = {}
    for a, b in segments:
        ia, ib = vid(a), vid(b)
        adjacency.setdefault(ia, []).append(ib)
        adjacency.setdefault(ib, []).append(ia)
    issues: list[str] = []
    for i, nbrs in sorted(adjacency.items()):
        if len(nbrs) != 2:
            x, y = vertices[i]
            issues.append(f"Edge.Cuts outline is not closed: endpoint ({x:.3f}, {y:.3f}) has degree {len(nbrs)}")
    seen = {0}
    stack = [0]
    while stack:
        for nxt in adjacency[stack.pop()]:
            if nxt not in seen:
                seen.add(nxt)
                stack.append(nxt)
    if len(seen) != len(vertices):
        issues.append("Edge.Cuts outline is not a single loop (disconnected segments)")
    return issues


def _property_value(fp: list[SExpr], name: str) -> str | None:
    for prop in _children(fp, "property"):
        if len(prop) > 2 and str(prop[1]) == name:
            return str(prop[2])
    return None


def validate_kicad_pcb_text(
    content: str,
    expected_refdes: set[str],
    expected_pad_nets: dict[tuple[str, str], str],
) -> list[str]:
    """Structural checks of ``.kicad_pcb`` text; returns human-readable issues (empty = valid)."""
    try:
        root = parse_sexpr(content)
    except ValueError as exc:
        return [f"s-expression is malformed (unbalanced or invalid): {exc}"]
    if not isinstance(root, list) or not root or root[0] != "kicad_pcb":
        return ["root node is not (kicad_pcb ...)"]

    issues: list[str] = []
    declared: dict[str, str] = {}
    for net in _children(root, "net"):
        if len(net) >= 2:
            declared[str(net[1])] = str(net[2]) if len(net) > 2 else ""
    issues.extend(_check_outline(root))

    ref_counts: dict[str, int] = {}
    pad_bindings: dict[tuple[str, str], list[str | None]] = {}
    for fp in _children(root, "footprint"):
        ref = _property_value(fp, "Reference")
        if ref is None:
            issues.append(f"footprint {fp[1] if len(fp) > 1 else '?'} has no Reference property")
            continue
        ref_counts[ref] = ref_counts.get(ref, 0) + 1
        for pad in _children(fp, "pad"):
            number = str(pad[1]) if len(pad) > 1 else ""
            net = _child(pad, "net")
            name: str | None = None
            if net is not None:
                idx = str(net[1]) if len(net) > 1 else ""
                if idx not in declared:
                    issues.append(f"{ref} pad {number!r} uses undeclared net index {idx}")
                    continue
                name = str(net[2]) if len(net) > 2 else declared[idx]
                if name != declared[idx]:
                    issues.append(
                        f"{ref} pad {number!r} net {idx} named {name!r} but declared as {declared[idx]!r}"
                    )
            pad_bindings.setdefault((ref, number), []).append(name)

    for ref in sorted(expected_refdes):
        count = ref_counts.get(ref, 0)
        if count != 1:
            issues.append(f"refdes {ref} appears {count} times (expected exactly once)")
    for (ref, number), want in sorted(expected_pad_nets.items()):
        got = pad_bindings.get((ref, number))
        if not got:
            issues.append(f"{ref} pad {number!r} not found (expected net {want!r})")
        elif any(g != want for g in got):
            issues.append(f"{ref} pad {number!r} nets {sorted({str(g) for g in got})} != expected {want!r}")
    return issues
