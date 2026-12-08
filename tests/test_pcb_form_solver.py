"""PCB form solver: frame, upstream/cavity/edge guards, edge placement, holes and mating keepouts."""

from __future__ import annotations

import pytest
from pydantic import ValidationError

from yuanmeng_mcp.models.catalog import FootprintGeometry
from yuanmeng_mcp.solvers.pcb_form import (
    PcbFormInput,
    footprint_board_aabb,
    solve_pcb_form,
)

_TOL = 1e-6


def _codes(items) -> set[str]:
    return {d.code for d in items}


def _errors(res) -> list:
    return [e for e in res.errors if e.severity == "error"]


def _by_local(res, prefix: str) -> list:
    return [p for p in res.placements if p.local_ref.startswith(prefix)]


def test_missing_or_stale_upstream_returns_upstream_stage_invalid(catalog, kin, circ_vert) -> None:
    res = solve_pcb_form(PcbFormInput(), None, None, catalog)
    assert "UPSTREAM_STAGE_INVALID" in _codes(res.errors)
    assert res.placements == []
    assert "vendor_ref_pending_ee_review" in res.verification_banner
    stale = solve_pcb_form(PcbFormInput(), kin, circ_vert, catalog, circuit_stage_status="stale")
    assert "UPSTREAM_STAGE_INVALID" in _codes(stale.errors)
    assert any(e.field == "circuit" for e in stale.errors)
    assert stale.placements == []


def test_edge_conflict_and_oversize_rejected(catalog, kin, circ_vert) -> None:
    conflict = solve_pcb_form(PcbFormInput(edge_assignments={"usb_c": "left"}), kin, circ_vert, catalog)
    assert "EDGE_CONFLICT" in _codes(conflict.errors)
    assert conflict.placements == []
    edge_err = next(e for e in conflict.errors if e.code == "EDGE_CONFLICT")
    assert edge_err.suggestion and "rear_center" in edge_err.suggestion

    cavity = kin.body_envelope.pcb_cavity_max_mm
    big = solve_pcb_form(PcbFormInput(board_length_mm=cavity[0] + 10), kin, circ_vert, catalog)
    assert "BOARD_EXCEEDS_CAVITY" in _codes(big.errors)
    assert big.placements == []

    with pytest.raises(ValidationError):
        PcbFormInput(board_width_mm=float("nan"))


def test_unknown_edge_key_and_shared_slot_rejected(catalog, kin, circ_vert) -> None:
    unknown = solve_pcb_form(PcbFormInput(edge_assignments={"hdmi": "rear"}), kin, circ_vert, catalog)
    assert "INVALID_INPUT" in _codes(unknown.errors)
    assert unknown.placements == []
    shared = solve_pcb_form(
        PcbFormInput(edge_assignments={"power_switch": "rear"}), kin, circ_vert, catalog
    )
    assert "EDGE_CONFLICT" in _codes(shared.errors)
    # Antenna keepout spans the whole front edge, so no other part may share it.
    front = solve_pcb_form(
        PcbFormInput(edge_assignments={"power_switch": "front_left"}), kin, circ_vert, catalog
    )
    assert "EDGE_CONFLICT" in _codes(front.errors)


def test_edge_parts_holes_and_vertical_keepouts(catalog, kin, circ_vert) -> None:
    res = solve_pcb_form(PcbFormInput(), kin, circ_vert, catalog)
    assert _errors(res) == [], res.errors
    L, W = res.board_length_mm, res.board_width_mm
    assert (L, W) == pytest.approx(kin.body_envelope.pcb_cavity_max_mm)
    assert res.kicad_pcb_disclaimer.startswith("v1 exports board.kicad_pcb")
    assert "vendor_ref_pending_ee_review" in res.verification_banner

    assert len(res.mounting_holes) == 4
    for h in res.mounting_holes:
        dists = [h.x_mm, L - h.x_mm, h.y_mm, W - h.y_mm]
        assert sum(1 for d in dists if abs(d - 4.0) < _TOL) == 2
        assert h.drill_mm == pytest.approx(2.7)
        assert h.keepout_radius_mm == pytest.approx(2.8)

    usb = _by_local(res, "J_USBC")
    assert len(usb) == 1 and usb[0].courtyard_board_mm[0] <= 0.5

    left = _by_local(res, "J_SRV_L")
    right = _by_local(res, "J_SRV_R")
    assert len(left) == 4 and len(right) == 4
    assert all(p.courtyard_board_mm[3] >= W - 0.5 for p in left)
    assert all(p.courtyard_board_mm[1] <= 0.5 for p in right)
    for bank in (left, right):
        for p in bank:
            assert 0.2 * L - _TOL <= p.courtyard_board_mm[0]
            assert p.courtyard_board_mm[2] <= 0.8 * L + _TOL

    srv_refs = {p.refdes for p in left + right}
    srv_keepouts = [k for k in res.mating_keepouts if k.refdes in srv_refs]
    assert len(srv_keepouts) == 8
    assert all(k.label == k.refdes for k in res.mating_keepouts)
    assert all(k.max_xyz_mm[2] >= 1.6 + 15.0 - _TOL for k in srv_keepouts)
    assert all(k.direction == "+Z" for k in srv_keepouts)

    ak = res.antenna_keepout
    assert ak is not None
    assert 0.0 - _TOL <= ak.x_min_mm and ak.x_max_mm <= L + _TOL
    assert 0.0 - _TOL <= ak.y_min_mm and ak.y_max_mm <= W + _TOL
    assert ak.x_max_mm == pytest.approx(L)


def test_right_angle_headers_drop_z_and_extend_outward(catalog, kin, circ_ra) -> None:
    res = solve_pcb_form(PcbFormInput(), kin, circ_ra, catalog)
    assert _errors(res) == [], res.errors
    W = res.board_width_mm
    left_refs = {p.refdes for p in _by_local(res, "J_SRV_L")}
    right_refs = {p.refdes for p in _by_local(res, "J_SRV_R")}
    srv = [k for k in res.mating_keepouts if k.refdes in left_refs | right_refs]
    assert len(srv) == 8
    assert all(k.max_xyz_mm[2] <= 5.5 for k in srv)
    assert all(k.direction == "edge_outward" for k in srv)
    assert all(k.max_xyz_mm[1] > W for k in srv if k.refdes in left_refs)
    assert all(k.min_xyz_mm[1] < 0 for k in srv if k.refdes in right_refs)
    # Courtyards still touch their own edge.
    assert all(p.courtyard_board_mm[3] >= W - 0.5 for p in _by_local(res, "J_SRV_L"))
    assert all(p.courtyard_board_mm[1] <= 0.5 for p in _by_local(res, "J_SRV_R"))


def test_footprint_board_aabb_rotation_convention() -> None:
    fp = FootprintGeometry(
        ref="Test:Box",
        courtyard_bbox_mm=(-1.0, -2.0, 3.0, 4.0),
        pads=[],
        named_pad_numbers=frozenset(),
        sha256="",
        source_text="",
    )
    assert footprint_board_aabb(fp, 10.0, 20.0, 0.0) == pytest.approx((9.0, 16.0, 13.0, 22.0))
    assert footprint_board_aabb(fp, 10.0, 20.0, 90.0) == pytest.approx((8.0, 19.0, 14.0, 23.0))


def test_esp32_occupancy_antenna_flush_and_full_width_keepout(catalog, kin, circ_vert) -> None:
    res = solve_pcb_form(PcbFormInput(), kin, circ_vert, catalog)
    L, W = res.board_length_mm, res.board_width_mm
    esp = _by_local(res, "U_MCU")
    assert len(esp) == 1
    x0, y0, x1, y1 = esp[0].courtyard_board_mm
    # Occupancy rect local x[-9.75, 9.75] y[-12.75, 13.45], antenna end flush at X = L.
    assert x1 == pytest.approx(L)
    assert x1 - x0 == pytest.approx(12.75 + 13.45)
    assert y1 - y0 == pytest.approx(19.5)
    assert (y0 + y1) / 2 == pytest.approx(W / 2)
    ak = res.antenna_keepout
    assert (ak.x_min_mm, ak.x_max_mm) == pytest.approx((L - 6.0, L))
    assert (ak.y_min_mm, ak.y_max_mm) == pytest.approx((0.0, W))


def test_rear_parts_face_rear_edge_and_keepouts_point_outward(catalog, kin, circ_vert) -> None:
    res = solve_pcb_form(PcbFormInput(), kin, circ_vert, catalog)
    W = res.board_width_mm
    by_local = {p.local_ref: p for p in res.placements}
    for ref in ("J_USBC", "SW_PWR", "J_BAT"):
        assert by_local[ref].courtyard_board_mm[0] == pytest.approx(0.0, abs=0.5)
        assert by_local[ref].zone.startswith("edge:rear")
    # Left third = high Y.
    sw = by_local["SW_PWR"].courtyard_board_mm
    bat = by_local["J_BAT"].courtyard_board_mm
    usb = by_local["J_USBC"].courtyard_board_mm
    assert bat[1] < usb[1] < sw[1]
    assert sw[3] <= W + _TOL and bat[1] >= -_TOL
    rear_keepouts = {k.refdes: k for k in res.mating_keepouts if k.direction == "edge_outward"}
    for ref in ("J_USBC", "SW_PWR", "J_BAT"):
        k = rear_keepouts[by_local[ref].refdes]
        assert k.max_xyz_mm[0] == pytest.approx(0.0)
        assert k.min_xyz_mm[0] < 0.0
    assert all(p.rotation_deg in (0.0, 90.0, 180.0, 270.0) for p in res.placements)
