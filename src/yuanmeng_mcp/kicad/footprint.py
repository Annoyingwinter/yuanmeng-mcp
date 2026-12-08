"""Parse vendored KiCad 8 ``.kicad_mod`` footprints into geometry models."""

from __future__ import annotations

import hashlib
import math

from yuanmeng_mcp.kicad.sexpr import SExpr, parse_sexpr
from yuanmeng_mcp.models.catalog import FootprintGeometry, PadGeometry

_PAD_TYPES = {"smd", "thru_hole", "np_thru_hole", "connect"}


def _children(node: SExpr, tag: str) -> list[list[SExpr]]:
    return [c for c in node if isinstance(c, list) and c and c[0] == tag]  # type: ignore[union-attr]


def _child(node: SExpr, tag: str) -> list[SExpr] | None:
    found = _children(node, tag)
    return found[0] if found else None


def _xy(node: list[SExpr] | None) -> tuple[float, float]:
    if node is None or len(node) < 3:
        raise ValueError("missing coordinate node")
    return float(node[1]), float(node[2])  # type: ignore[arg-type]


def _layer_names(node: SExpr) -> list[str]:
    layer = _child(node, "layer")
    if layer is not None:
        return [str(x) for x in layer[1:]]
    layers = _child(node, "layers")
    return [str(x) for x in layers[1:]] if layers else []


def _arc_points(
    start: tuple[float, float], mid: tuple[float, float], end: tuple[float, float]
) -> list[tuple[float, float]]:
    """Bounding-relevant points of a three-point arc: endpoints plus swept cardinal extremes."""
    (x1, y1), (x2, y2), (x3, y3) = start, mid, end
    d = 2 * (x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2))
    if abs(d) < 1e-12:
        return [start, mid, end]
    ux = ((x1**2 + y1**2) * (y2 - y3) + (x2**2 + y2**2) * (y3 - y1) + (x3**2 + y3**2) * (y1 - y2)) / d
    uy = ((x1**2 + y1**2) * (x3 - x2) + (x2**2 + y2**2) * (x1 - x3) + (x3**2 + y3**2) * (x2 - x1)) / d
    r = math.hypot(x1 - ux, y1 - uy)
    a1 = math.atan2(y1 - uy, x1 - ux)
    a2 = math.atan2(y2 - uy, x2 - ux)
    a3 = math.atan2(y3 - uy, x3 - ux)

    def ccw(a: float, b: float) -> float:
        return (b - a) % (2 * math.pi)

    pts = [start, end]
    # Arc passes through mid: sweep direction is the one where mid lies between start and end.
    ccw_sweep = ccw(a1, a3) if ccw(a1, a2) <= ccw(a1, a3) else None
    for k in range(4):
        ang = k * math.pi / 2
        if ccw_sweep is not None:
            inside = ccw(a1, ang) <= ccw_sweep
        else:
            inside = ccw(ang, a1) <= ccw(a3, a1)
        if inside:
            pts.append((ux + r * math.cos(ang), uy + r * math.sin(ang)))
    return pts


def _pts_points(pts: list[SExpr] | None) -> list[tuple[float, float]]:
    """Points of a ``(pts ...)`` node: ``xy`` vertices plus swept extremes of ``arc`` segments."""
    out: list[tuple[float, float]] = []
    if pts is None:
        return out
    for p in pts[1:]:
        if not isinstance(p, list) or not p:
            continue
        if p[0] == "xy":
            out.append(_xy(p))
        elif p[0] == "arc":
            out.extend(_arc_points(_xy(_child(p, "start")), _xy(_child(p, "mid")), _xy(_child(p, "end"))))
    return out


def _layer_points(root: SExpr, layer: str) -> list[tuple[float, float]]:
    """Bounding-relevant points of every graphic item drawn on ``layer``."""
    pts: list[tuple[float, float]] = []
    for tag in ("fp_line", "fp_rect", "fp_circle", "fp_arc", "fp_poly"):
        for item in _children(root, tag):
            if layer not in _layer_names(item):
                continue
            if tag in ("fp_line", "fp_rect"):
                pts.append(_xy(_child(item, "start")))
                pts.append(_xy(_child(item, "end")))
            elif tag == "fp_circle":
                cx, cy = _xy(_child(item, "center"))
                ex, ey = _xy(_child(item, "end"))
                r = math.hypot(ex - cx, ey - cy)
                pts.extend([(cx - r, cy - r), (cx + r, cy + r)])
            elif tag == "fp_arc":
                pts.extend(
                    _arc_points(
                        _xy(_child(item, "start")),
                        _xy(_child(item, "mid")),
                        _xy(_child(item, "end")),
                    )
                )
            else:
                pts.extend(_pts_points(_child(item, "pts")))
    return pts


def _bbox(pts: list[tuple[float, float]]) -> tuple[float, float, float, float]:
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    return (min(xs), min(ys), max(xs), max(ys))


def _keepout_zone_bboxes(root: SExpr) -> list[tuple[float, float, float, float]]:
    """Local bbox of each ``(zone ... (keepout ...) (polygon (pts ...)))`` in the footprint."""
    out: list[tuple[float, float, float, float]] = []
    for zone in _children(root, "zone"):
        if _child(zone, "keepout") is None:
            continue
        pts: list[tuple[float, float]] = []
        for poly in _children(zone, "polygon"):
            pts.extend(_pts_points(_child(poly, "pts")))
        if pts:
            out.append(_bbox(pts))
    return out


def _pad_points(pad: PadGeometry) -> list[tuple[float, float]]:
    """Corners of the pad rectangle (rotated by its angle) in footprint-local coordinates."""
    hw, hh = pad.size_mm[0] / 2, pad.size_mm[1] / 2
    a = math.radians(pad.angle_deg)
    c, s = math.cos(a), math.sin(a)
    cx, cy = pad.at_mm
    return [(cx + dx * c - dy * s, cy + dx * s + dy * c) for dx, dy in ((-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh))]


def _inside_closed(p: tuple[float, float], box: tuple[float, float, float, float], eps: float = 1e-9) -> bool:
    return box[0] - eps <= p[0] <= box[2] + eps and box[1] - eps <= p[1] <= box[3] + eps


def _occupancy_bbox(
    courtyard: list[tuple[float, float]],
    keepouts: list[tuple[float, float, float, float]],
    fab: list[tuple[float, float]],
    pads: list[PadGeometry],
) -> tuple[float, float, float, float]:
    """Physical body footprint: the courtyard bbox, or for footprints carrying keepout zones the
    bbox of courtyard vertices lying outside every (closed) keepout bbox, united with the F.Fab
    outline and all pad rectangles. For ESP32-S3-WROOM-1 this drops the 48 mm antenna-clearance
    wing of the T-shaped courtyard and keeps the module body including its antenna end."""
    if not keepouts:
        return _bbox(courtyard)
    pts = [p for p in courtyard if not any(_inside_closed(p, k) for k in keepouts)]
    pts.extend(fab)
    for pad in pads:
        pts.extend(_pad_points(pad))
    return _bbox(pts) if pts else _bbox(courtyard)


def _parse_pad(item: list[SExpr]) -> PadGeometry:
    number = str(item[1])
    pad_type = str(item[2])
    shape = str(item[3])
    if pad_type not in _PAD_TYPES:
        raise ValueError(f"unsupported pad type {pad_type!r}")
    at = _child(item, "at")
    if at is None:
        raise ValueError(f"pad {number!r} has no (at ...)")
    x, y = _xy(at)
    angle = float(at[3]) if len(at) > 3 else 0.0  # type: ignore[arg-type]
    size = _child(item, "size")
    w, h = _xy(size)
    drill_node = _child(item, "drill")
    drill: float | None = None
    if drill_node is not None:
        nums = [t for t in drill_node[1:] if isinstance(t, str) and t != "oval"]
        if nums:
            drill = float(nums[0])
    return PadGeometry(
        number=number,
        pad_type=pad_type,  # type: ignore[arg-type]
        shape=shape,
        at_mm=(x, y),
        angle_deg=angle,
        size_mm=(w, h),
        drill_mm=drill,
        layers=_layer_names(item),
    )


def parse_footprint(ref: str, text: str) -> FootprintGeometry:
    """Parse ``text`` of a ``.kicad_mod`` file into :class:`FootprintGeometry`."""
    root = parse_sexpr(text)
    if not isinstance(root, list) or not root or root[0] != "footprint":
        raise ValueError(f"{ref}: not a KiCad footprint s-expression")
    pts = _layer_points(root, "F.CrtYd")
    if not pts:
        raise ValueError(f"{ref}: footprint has no F.CrtYd geometry")
    pads = [_parse_pad(p) for p in _children(root, "pad")]
    keepouts = _keepout_zone_bboxes(root)
    named = frozenset(
        p.number for p in pads if p.number != "" and p.pad_type != "np_thru_hole"
    )
    return FootprintGeometry(
        ref=ref,
        courtyard_bbox_mm=_bbox(pts),
        pads=pads,
        named_pad_numbers=named,
        sha256=hashlib.sha256(text.encode("utf-8")).hexdigest(),
        source_text=text,
        keepout_zones_mm=keepouts,
        occupancy_bbox_mm=_occupancy_bbox(pts, keepouts, _layer_points(root, "F.Fab"), pads),
    )
