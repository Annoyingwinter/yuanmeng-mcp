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


def _courtyard_points(root: SExpr) -> list[tuple[float, float]]:
    pts: list[tuple[float, float]] = []
    for tag in ("fp_line", "fp_rect", "fp_circle", "fp_arc", "fp_poly"):
        for item in _children(root, tag):
            if "F.CrtYd" not in _layer_names(item):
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
                poly = _child(item, "pts")
                if poly is None:
                    continue
                pts.extend(_xy(p) for p in poly[1:] if isinstance(p, list) and p and p[0] == "xy")
    return pts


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
    pts = _courtyard_points(root)
    if not pts:
        raise ValueError(f"{ref}: footprint has no F.CrtYd geometry")
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    pads = [_parse_pad(p) for p in _children(root, "pad")]
    named = frozenset(
        p.number for p in pads if p.number != "" and p.pad_type != "np_thru_hole"
    )
    return FootprintGeometry(
        ref=ref,
        courtyard_bbox_mm=(min(xs), min(ys), max(xs), max(ys)),
        pads=pads,
        named_pad_numbers=named,
        sha256=hashlib.sha256(text.encode("utf-8")).hexdigest(),
        source_text=text,
    )
