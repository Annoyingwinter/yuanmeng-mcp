from pathlib import Path

from yuanmeng_mcp.exporters.pcb_3d import export_pcb_3d


def test_export_step_and_glb(pcb_vert, tmp_path: Path):
    out = tmp_path / "圆梦测试"
    res = export_pcb_3d(pcb_vert, out)
    step = Path(res.step_path)
    glb = Path(res.glb_path)
    assert step.stat().st_size > 5000
    assert step.read_bytes().startswith(b"ISO-10303-21;")
    assert glb.read_bytes()[:4] == b"glTF"
    assert glb.stat().st_size > 2000
    assert res.part_count == len(pcb_vert.placements) + 1
    assert res.max_z_mm > pcb_vert.board_thickness_mm
    assert res.overall_bbox_mm[0] >= pcb_vert.board_length_mm - 0.01


def test_right_angle_lowers_max_z(pcb_vert, pcb_ra, tmp_path: Path):
    res_vert = export_pcb_3d(pcb_vert, tmp_path / "v")
    res_ra = export_pcb_3d(pcb_ra, tmp_path / "r")
    # The 14 mm XT30 plug is the tallest body in both variants, so compare the headers.
    assert res_ra.header_max_z_mm < res_vert.header_max_z_mm
    assert res_ra.max_z_mm <= res_vert.max_z_mm
