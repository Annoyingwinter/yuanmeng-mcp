"""build123d PCB assembly exporter (STEP + GLB). Form/clearance model, not a render."""

from __future__ import annotations

import shutil
import tempfile
from pathlib import Path

from pydantic import BaseModel

from yuanmeng_mcp.solvers.pcb_form import PcbFormResult

STEP_NAME = "pcb_assembly.step"
GLB_NAME = "pcb_assembly.glb"


class Pcb3DExportResult(BaseModel):
    step_path: str
    glb_path: str
    overall_bbox_mm: tuple[float, float, float]
    max_z_mm: float
    part_count: int
    # Top of the tallest pin-header part (the XT30 power plug dominates max_z_mm in both variants).
    header_max_z_mm: float = 0.0


def _box(bd, xmin, ymin, zmin, xmax, ymax, zmax):
    dx, dy, dz = xmax - xmin, ymax - ymin, zmax - zmin
    return bd.Pos((xmin + xmax) / 2, (ymin + ymax) / 2, zmin) * bd.Box(
        dx, dy, dz, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
    )


def _is_header(p) -> bool:
    return p.component_id.startswith("conn_pinheader_1x") or "PinHeader" in p.kicad_footprint_ref


def _is_ra(p) -> bool:
    return p.component_id.endswith("_ra") or "Horizontal" in p.kicad_footprint_ref


def _build_part(bd, p, top: float, board_l: float, board_w: float):
    """Return (compound-of-solids, top_z)."""
    x0, y0, x1, y1 = p.courtyard_board_mm
    h = max(p.height_mm, 0.1)
    solids = []
    if p.component_id.startswith("esp32") or "ESP32" in p.kicad_footprint_ref:
        # Shield (~70 % of length from the rear) plus thinner antenna section at the front edge.
        split = x0 + (x1 - x0) * 0.7
        solids.append(_box(bd, x0, y0, top, split, y1, top + h))
        solids.append(_box(bd, split, y0, top, x1, y1, top + min(1.0, h)))
        zmax = top + h
    elif _is_header(p) and _is_ra(p):
        # Low body plus horizontal pins pointing to the nearest side edge.
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        dists = {"-x": cx, "+x": board_l - cx, "-y": cy, "+y": board_w - cy}
        side = min(dists, key=dists.get)
        body_h = min(h, 2.5)
        pin_t, pin_z = 0.64, top + body_h / 2
        solids.append(_box(bd, x0, y0, top, x1, y1, top + body_h))
        n = max(1, int(round(max(x1 - x0, y1 - y0) / 2.54)))
        for i in range(n):
            if side in ("-x", "+x"):
                py = y0 + (y1 - y0) * (i + 0.5) / n
                lo, hi = (x0 - 6.0, x0) if side == "-x" else (x1, x1 + 6.0)
                solids.append(_box(bd, lo, py - pin_t / 2, pin_z - pin_t / 2,
                                   hi, py + pin_t / 2, pin_z + pin_t / 2))
            else:
                px = x0 + (x1 - x0) * (i + 0.5) / n
                lo, hi = (y0 - 6.0, y0) if side == "-y" else (y1, y1 + 6.0)
                solids.append(_box(bd, px - pin_t / 2, lo, pin_z - pin_t / 2,
                                   px + pin_t / 2, hi, pin_z + pin_t / 2))
        zmax = top + body_h
    elif _is_header(p):
        # Plastic body plus vertical pin stubs reaching the part height.
        body_h = min(2.5, h)
        pin_t = 0.64
        solids.append(_box(bd, x0, y0, top, x1, y1, top + body_h))
        n = max(1, int(round(max(x1 - x0, y1 - y0) / 2.54)))
        for i in range(n):
            if (x1 - x0) >= (y1 - y0):
                cx, cy = x0 + (x1 - x0) * (i + 0.5) / n, (y0 + y1) / 2
            else:
                cx, cy = (x0 + x1) / 2, y0 + (y1 - y0) * (i + 0.5) / n
            solids.append(_box(bd, cx - pin_t / 2, cy - pin_t / 2, top + body_h,
                               cx + pin_t / 2, cy + pin_t / 2, top + h))
        zmax = top + h
    else:
        solids.append(_box(bd, x0, y0, top, x1, y1, top + h))
        zmax = top + h
    shape = solids[0] if len(solids) == 1 else bd.Compound(children=solids)
    return shape, zmax


def _remove(*paths: Path) -> None:
    for path in paths:
        path.unlink(missing_ok=True)


def _export_files(bd, root, step_path: Path, glb_path: Path) -> None:
    """Write STEP + GLB; raise unless both writers report success and both files are non-empty.

    ``build123d.export_gltf`` returns ``False`` instead of raising when the write fails."""
    if not bd.export_step(root, str(step_path)):
        raise RuntimeError(f"STEP writer reported failure for {step_path.name}")
    if not bd.export_gltf(root, str(glb_path), binary=True):
        raise RuntimeError(f"GLB writer reported failure for {glb_path.name}")
    for path in (step_path, glb_path):
        if not path.is_file() or path.stat().st_size == 0:
            raise RuntimeError(f"{path.name} is missing or empty after export")


def export_pcb_3d(pcb: PcbFormResult, output_dir: Path) -> Pcb3DExportResult:
    import build123d as bd  # lazy: heavy OCP import must not load with the MCP server

    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    L, W, T = pcb.board_length_mm, pcb.board_width_mm, pcb.board_thickness_mm

    board = _box(bd, 0, 0, 0, L, W, T)
    r = pcb.corner_radius_mm
    if r > 0:
        board = bd.fillet(board.edges().filter_by(bd.Axis.Z), radius=r)
    for hole in pcb.mounting_holes:
        cutter = bd.Pos(hole.x_mm, hole.y_mm, -1.0) * bd.Cylinder(
            hole.drill_mm / 2, T + 2.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
        )
        board = board - cutter
    board.label = "PCB"
    parts = [board]
    max_z = T
    header_z = T
    for p in pcb.placements:
        shape, zmax = _build_part(bd, p, T, L, W)
        shape.label = p.refdes
        parts.append(shape)
        max_z = max(max_z, zmax)
        if _is_header(p):
            header_z = max(header_z, zmax)

    root = bd.Compound(children=parts, label="pcb_assembly")
    bb = root.bounding_box()
    bbox = (round(bb.size.X, 3), round(bb.size.Y, 3), round(bb.size.Z, 3))

    step_path = output_dir / STEP_NAME
    glb_path = output_dir / GLB_NAME
    # Never let a previous run's files pass for fresh output.
    _remove(step_path, glb_path)
    try:
        _export_files(bd, root, step_path, glb_path)
    except Exception as direct_exc:
        _remove(step_path, glb_path)
        # OCC writers can fail on non-ASCII paths: write to an ASCII temp dir and move.
        try:
            with tempfile.TemporaryDirectory() as td:
                tstep, tglb = Path(td) / STEP_NAME, Path(td) / GLB_NAME
                _export_files(bd, root, tstep, tglb)
                shutil.move(str(tstep), str(step_path))
                shutil.move(str(tglb), str(glb_path))
        except Exception as fallback_exc:
            _remove(step_path, glb_path)
            raise RuntimeError(
                f"PCB 3D (STEP/GLB) export failed: {fallback_exc} "
                f"(direct write to {output_dir} failed first: {direct_exc})"
            ) from fallback_exc

    return Pcb3DExportResult(
        step_path=str(step_path),
        glb_path=str(glb_path),
        overall_bbox_mm=bbox,
        max_z_mm=round(max_z, 3),
        part_count=len(parts),
        header_max_z_mm=round(header_z, 3),
    )
