"""Pure-Python KiCad 8 ``.kicad_pcb`` exporter and structural validator."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from yuanmeng_mcp.exporters.kicad_pcb import export_kicad_pcb, validate_kicad_pcb_text
from yuanmeng_mcp.kicad.sexpr import parse_sexpr

_TOL = 1e-6


def _children(node, tag: str) -> list:
    return [c for c in node if isinstance(c, list) and c and c[0] == tag]


def _child(node, tag: str):
    found = _children(node, tag)
    return found[0] if found else None


def _prop(fp, name: str) -> str | None:
    for p in _children(fp, "property"):
        if str(p[1]) == name:
            return str(p[2])
    return None


def _footprint_by_ref(root, refdes: str):
    found = [fp for fp in _children(root, "footprint") if _prop(fp, "Reference") == refdes]
    assert len(found) == 1, refdes
    return found[0]


def _expected(circuit, pcb) -> tuple[set[str], dict[tuple[str, str], str]]:
    refdes = {p.refdes for p in pcb.placements}
    pad_nets = {
        (r.refdes, r.pin_num): r.net_name
        for r in circuit.pin_rows
        if r.net_name and r.net_name != "UNCONNECTED"
    }
    return refdes, pad_nets


def _export(pcb, circuit, catalog, path: Path) -> str:
    out = export_kicad_pcb(pcb, circuit, catalog, path)
    assert out == path
    return path.read_text(encoding="utf-8")


@pytest.fixture(scope="module")
def board_text(pcb_vert, circ_vert, catalog, tmp_path_factory) -> str:
    return _export(pcb_vert, circ_vert, catalog, tmp_path_factory.mktemp("kpcb") / "board.kicad_pcb")


def test_export_has_full_pad_net_coverage(board_text, pcb_vert, circ_vert) -> None:
    refdes, pad_nets = _expected(circ_vert, pcb_vert)
    assert validate_kicad_pcb_text(board_text, refdes, pad_nets) == []
    assert "(version 20240108)" in board_text
    assert '(44 "Edge.Cuts" user)' in board_text
    assert '(property "LCSC"' in board_text

    esp = next(p for p in pcb_vert.placements if p.kicad_footprint_ref == "RF_Module:ESP32-S3-WROOM-1")
    assert pad_nets[(esp.refdes, "41")] == "GND"
    root = parse_sexpr(board_text)
    fp = _footprint_by_ref(root, esp.refdes)
    pads41 = [p for p in _children(fp, "pad") if str(p[1]) == "41"]
    assert len(pads41) == 13
    assert all(str(_child(p, "net")[2]) == "GND" for p in pads41)

    # Unconnected pins (USB-C SBU1/SBU2) and unnamed / NPTH pads carry no net.
    usb = next(p for p in pcb_vert.placements if p.kicad_footprint_ref.startswith("Connector_USB:"))
    ufp = _footprint_by_ref(root, usb.refdes)
    for pad in _children(ufp, "pad"):
        if str(pad[1]) in {"A8", "B8", ""}:
            assert _child(pad, "net") is None, pad[1]

    # Every footprint carries the procurement ref; mounting holes are present.
    for p in pcb_vert.placements:
        assert _prop(_footprint_by_ref(root, p.refdes), "LCSC") == p.procurement_ref
        assert _prop(_footprint_by_ref(root, p.refdes), "Value") == p.value
    holes = [fp for fp in _children(root, "footprint") if str(fp[1]) == "MountingHole:MountingHole_2.7mm_M2.5"]
    assert len(holes) == 4
    for h in holes:
        (pad,) = _children(h, "pad")
        assert [str(t) for t in pad[1:4]] == ["", "np_thru_hole", "circle"]
        assert float(_child(pad, "drill")[1]) == pytest.approx(2.7)

    # Vendored-library noise is stripped and uuids are unique across the board.
    assert "(generator_version \"8.0\")" not in board_text
    assert "fp_text" not in board_text
    uuids = []

    def walk(node):
        if isinstance(node, list):
            if node and node[0] == "uuid":
                uuids.append(str(node[1]))
            for c in node:
                walk(c)

    walk(root)
    assert len(uuids) == len(set(uuids)) > 500


def test_pad_angles_are_absolute(board_text, pcb_vert, catalog) -> None:
    root = parse_sexpr(board_text)
    usb = next(p for p in pcb_vert.placements if p.kicad_footprint_ref.startswith("Connector_USB:"))
    assert usb.rotation_deg == 270.0
    fp = _footprint_by_ref(root, usb.refdes)
    geo = catalog.get_footprint(usb.kicad_footprint_ref)
    out_pads = _children(fp, "pad")
    assert len(out_pads) == len(geo.pads)
    for src, out in zip(geo.pads, out_pads):
        at = _child(out, "at")
        assert (float(at[1]), float(at[2])) == pytest.approx(src.at_mm)
        angle = float(at[3]) if len(at) > 3 else 0.0
        assert angle == pytest.approx((src.angle_deg + usb.rotation_deg) % 360.0)


def test_footprint_zone_is_board_absolute(board_text, pcb_vert) -> None:
    """Footprint-level zones are stored in board coordinates in a .kicad_pcb (unlike fp_* items)."""
    root = parse_sexpr(board_text)
    esp = next(p for p in pcb_vert.placements if p.kicad_footprint_ref == "RF_Module:ESP32-S3-WROOM-1")
    fp = _footprint_by_ref(root, esp.refdes)
    (zone,) = _children(fp, "zone")
    pts = [(float(x[1]), float(x[2])) for x in _child(_child(zone, "polygon"), "pts")[1:]]
    kx, ky = 100.0 + esp.x_mm, 100.0 + (pcb_vert.board_width_mm - esp.y_mm)
    a = math.radians(esp.rotation_deg)
    expected = [
        (kx + lx * math.cos(a) + ly * math.sin(a), ky - lx * math.sin(a) + ly * math.cos(a))
        for lx, ly in [(-24, -6.75), (24, -6.75), (24, -27.75), (-24, -27.75)]
    ]
    assert len(pts) == 4
    for got, want in zip(pts, expected):
        assert got == pytest.approx(want, abs=_TOL)


def test_export_is_deterministic(pcb_vert, circ_vert, catalog, tmp_path) -> None:
    a = export_kicad_pcb(pcb_vert, circ_vert, catalog, tmp_path / "a.kicad_pcb")
    b = export_kicad_pcb(pcb_vert, circ_vert, catalog, tmp_path / "b.kicad_pcb")
    assert a.read_bytes() == b.read_bytes()
    assert b"\r\n" not in a.read_bytes()


def test_kicad_coordinates_flip_y(board_text, pcb_vert) -> None:
    root = parse_sexpr(board_text)
    usb = next(p for p in pcb_vert.placements if p.kicad_footprint_ref.startswith("Connector_USB:"))
    at = _child(_footprint_by_ref(root, usb.refdes), "at")
    rot = float(at[3]) if len(at) > 3 else 0.0
    W = pcb_vert.board_width_mm
    assert float(at[1]) == pytest.approx(100.0 + usb.x_mm, abs=_TOL)
    assert float(at[2]) == pytest.approx(100.0 + W - usb.y_mm, abs=_TOL)
    assert rot == pytest.approx(usb.rotation_deg, abs=_TOL)


def test_four_layer_table(pcb_vert, circ_vert, catalog, tmp_path) -> None:
    two = _export(pcb_vert, circ_vert, catalog, tmp_path / "two.kicad_pcb")
    assert "In1.Cu" not in two and "In2.Cu" not in two
    assert '(0 "F.Cu" signal)' in two and '(31 "B.Cu" signal)' in two
    four_pcb = pcb_vert.model_copy(update={"target_layers": 4})
    four = _export(four_pcb, circ_vert, catalog, tmp_path / "four.kicad_pcb")
    assert '(1 "In1.Cu" signal)' in four and '(2 "In2.Cu" signal)' in four
    refdes, pad_nets = _expected(circ_vert, pcb_vert)
    assert validate_kicad_pcb_text(four, refdes, pad_nets) == []


def test_validator_catches_errors(board_text, pcb_vert, circ_vert) -> None:
    refdes, pad_nets = _expected(circ_vert, pcb_vert)

    assert validate_kicad_pcb_text(board_text.rstrip()[:-1], refdes, pad_nets)  # unbalanced paren
    assert validate_kicad_pcb_text(board_text, refdes | {"U999"}, pad_nets)  # missing refdes

    key = next(k for k, v in pad_nets.items() if v == "GND")
    wrong = dict(pad_nets)
    wrong[key] = "+3V3"
    assert validate_kicad_pcb_text(board_text, refdes, wrong)  # wrong pad net

    # Open outline: drop the first Edge.Cuts gr_line.
    start = board_text.index("(gr_line")
    end = board_text.index("(gr_", start + 1)
    opened = board_text[:start] + board_text[end:]
    issues = validate_kicad_pcb_text(opened, refdes, pad_nets)
    assert any("Edge.Cuts" in i for i in issues), issues

    # Undeclared pad net index.
    bad_net = board_text.replace('(net 1 "', '(net 9991 "', 1)  # re-number the declaration only
    assert validate_kicad_pcb_text(bad_net, refdes, pad_nets)


def test_sharp_corner_outline(pcb_vert, circ_vert, catalog, tmp_path) -> None:
    sharp = pcb_vert.model_copy(update={"corner_radius_mm": 0.0})
    text = _export(sharp, circ_vert, catalog, tmp_path / "sharp.kicad_pcb")
    assert text.count("(gr_line") == 4 and "(gr_arc" not in text
    refdes, pad_nets = _expected(circ_vert, pcb_vert)
    assert validate_kicad_pcb_text(text, refdes, pad_nets) == []


def test_title_block_carries_disclaimer(board_text) -> None:
    root = parse_sexpr(board_text)
    tags = [c[0] for c in root if isinstance(c, list)]
    # KiCad 8 writes title_block right after paper.
    assert tags.index("title_block") == tags.index("paper") + 1
    tb = _child(root, "title_block")
    assert _child(tb, "title") is not None and str(_child(tb, "title")[1]).strip()
    comments = {str(c[1]): str(c[2]) for c in _children(tb, "comment")}
    assert "vendor_ref_pending_ee_review" in comments["1"]
    assert ".kicad_sch" in comments["2"] and "back-annotation" in comments["2"]
