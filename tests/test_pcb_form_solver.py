"""PCB form solver: frame, upstream/cavity/edge guards, edge placement, holes and mating keepouts."""

from __future__ import annotations

import pytest
from pydantic import ValidationError

from yuanmeng_mcp.models.catalog import FootprintGeometry
from yuanmeng_mcp.solvers.pcb_form import (
    PcbFormInput,
    check_courtyards,
    count_segment_crossings,
    evaluate_power_corridors,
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


def _overlap(a, b) -> float:
    """Smaller side of the intersection of two (x0, y0, x1, y1) rectangles (<= 0: disjoint)."""
    return min(min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1]))


def _hole_square(h):
    r = h.keepout_radius_mm
    return (h.x_mm - r, h.y_mm - r, h.x_mm + r, h.y_mm + r)


def _zone_rect(z):
    return (z.x_min_mm, z.y_min_mm, z.x_max_mm, z.y_max_mm)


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
    # Unknown keys (typos) are rejected by the input model, before any solve or store mutation.
    with pytest.raises(ValidationError) as exc:
        PcbFormInput(edge_assignments={"usbc": "rear_right"})
    assert "usbc" in str(exc.value)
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

    # Ruling 6: side inset (Y) is 4.0; the end inset (X) is >= 4.0 and grows until the hole's
    # keepout square clears every courtyard and the antenna zone.
    assert len(res.mounting_holes) == 4
    for h in res.mounting_holes:
        assert min(h.y_mm, W - h.y_mm) == pytest.approx(4.0)
        assert min(h.x_mm, L - h.x_mm) >= 4.0 - _TOL
        assert h.drill_mm == pytest.approx(2.7)
        assert h.keepout_radius_mm == pytest.approx(2.8)
        sq = _hole_square(h)
        for p in res.placements:
            assert _overlap(sq, p.courtyard_board_mm) <= 0.01, (h.id, p.refdes)
        assert _overlap(sq, _zone_rect(res.antenna_keepout)) <= 0.01, h.id
    rear_sq_hi = max(_hole_square(h)[2] for h in res.mounting_holes if h.x_mm < L / 2)
    front_sq_lo = min(_hole_square(h)[0] for h in res.mounting_holes if h.x_mm > L / 2)

    usb = _by_local(res, "J_USBC")
    assert len(usb) == 1 and usb[0].courtyard_board_mm[0] <= 0.5

    left = _by_local(res, "J_SRV_L")
    right = _by_local(res, "J_SRV_R")
    assert len(left) == 4 and len(right) == 4
    assert all(p.courtyard_board_mm[3] >= W - 0.5 for p in left)
    assert all(p.courtyard_board_mm[1] <= 0.5 for p in right)
    for bank in (left, right):
        for p in bank:
            assert rear_sq_hi + 0.5 - _TOL <= p.courtyard_board_mm[0]
            assert p.courtyard_board_mm[2] <= front_sq_lo - 0.5 + _TOL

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


# --------------------------------------------------------------------------- Task 3: interior


def test_default_layout_places_every_component_without_overlap(pcb_vert, circ_vert, kin) -> None:
    res = pcb_vert
    assert _errors(res) == [], res.errors
    assert "EDGE_PARTS_CROWDED" not in _codes(res.warnings)
    assert {p.refdes for p in res.placements} == {c.refdes for c in circ_vert.components}
    boxes = [(p.refdes, p.courtyard_board_mm) for p in res.placements]
    for i, (ra, a) in enumerate(boxes):
        for rb, b in boxes[i + 1:]:
            assert _overlap(a, b) <= 0.01, (ra, rb)
    holes = [_hole_square(h) for h in res.mounting_holes]
    zone = _zone_rect(res.antenna_keepout)
    esp = _by_local(res, "U_MCU")[0].refdes
    L, W = res.board_length_mm, res.board_width_mm
    for ref, box in boxes:
        assert all(_overlap(box, sq) <= 0.01 for sq in holes), ref
        if ref != esp:
            assert _overlap(box, zone) <= 0.01, ref
        assert box[0] >= -0.01 and box[1] >= -0.01, ref
        assert box[2] <= L + 0.01 and box[3] <= W + 0.01, ref
    cavity = kin.body_envelope.pcb_cavity_max_mm
    assert L <= cavity[0] + _TOL and W <= cavity[1] + _TOL
    assert all(p.rotation_deg in (0.0, 90.0, 180.0, 270.0) for p in res.placements)


def test_right_angle_layout_is_complete(pcb_ra, circ_ra) -> None:
    assert {p.refdes for p in pcb_ra.placements} == {c.refdes for c in circ_ra.components}
    assert len(pcb_ra.power_corridors) == 2
    assert all(c.passed for c in pcb_ra.power_corridors)


def test_power_corridors_pass_at_4mm(pcb_vert) -> None:
    reports = pcb_vert.power_corridors
    assert len(reports) == 2
    assert {r.rail_net for r in reports} == {"+5V_SERVO_L", "+5V_SERVO_R"}
    for r in reports:
        assert r.passed and r.min_width_mm >= 4.0, r
        x0, y0, x1, y1 = r.corridor_rect_mm
        assert x1 > x0 and y1 - y0 == pytest.approx(r.min_width_mm)


def test_blocked_corridor_fails_with_power_corridor_blocked(pcb_vert, circ_vert, catalog) -> None:
    rep = next(r for r in pcb_vert.power_corridors if r.rail_net == "+5V_SERVO_L")
    x0, y0, x1, y1 = rep.corridor_rect_mm
    blocker = next(p for p in pcb_vert.placements if p.local_ref == "R_PWM_L0").model_copy()
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    w = blocker.courtyard_board_mm[2] - blocker.courtyard_board_mm[0]
    h = blocker.courtyard_board_mm[3] - blocker.courtyard_board_mm[1]
    blocker.courtyard_board_mm = (cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)
    blocked = pcb_vert.model_copy(deep=True)
    blocked.placements = [p for p in blocked.placements if p.refdes != blocker.refdes] + [blocker]
    reports, errors = evaluate_power_corridors(blocked, circ_vert, catalog)
    left = next(r for r in reports if r.rail_net == "+5V_SERVO_L")
    assert not left.passed and left.min_width_mm < 4.0
    assert "POWER_CORRIDOR_BLOCKED" in _codes(errors)
    # The untouched layout re-evaluates clean.
    reports0, errors0 = evaluate_power_corridors(pcb_vert, circ_vert, catalog)
    assert errors0 == [] and reports0 == pcb_vert.power_corridors


def _bank_box(res, side: str):
    boxes = [p.courtyard_board_mm for p in res.placements if p.local_ref.startswith(f"J_SRV_{side}")]
    return (min(b[0] for b in boxes), min(b[1] for b in boxes),
            max(b[2] for b in boxes), max(b[3] for b in boxes))


def test_corridor_is_measured_inboard_of_bank_courtyard(pcb_vert, pcb_ra) -> None:
    for res in (pcb_vert, pcb_ra):
        for rail, side in (("+5V_SERVO_L", "L"), ("+5V_SERVO_R", "R")):
            rep = next(r for r in res.power_corridors if r.rail_net == rail)
            bank = _bank_box(res, side)
            rect = rep.corridor_rect_mm
            assert rep.passed and rep.min_width_mm >= 4.0, rep
            # The bank courtyards bound the corridor; none of the header depth counts as corridor.
            assert _overlap(rect, bank) <= _TOL, (rail, rect, bank)
            # The corridor starts at the bank's inner courtyard edge.
            inner = bank[1] if side == "L" else bank[3]
            assert (rect[3] if side == "L" else rect[1]) == pytest.approx(inner), (rail, rect, bank)


def test_part_one_mm_inboard_of_bank_fails_corridor(pcb_vert, circ_vert, catalog) -> None:
    bank = _bank_box(pcb_vert, "L")
    blocker = next(p for p in pcb_vert.placements if p.local_ref == "R_PWM_L0").model_copy()
    x0, y0, x1, y1 = blocker.courtyard_board_mm
    cx, top = (bank[0] + bank[2]) / 2, bank[1] - 1.0
    blocker.courtyard_board_mm = (cx - (x1 - x0) / 2, top - (y1 - y0), cx + (x1 - x0) / 2, top)
    moved = pcb_vert.model_copy(deep=True)
    moved.placements = [p for p in moved.placements if p.refdes != blocker.refdes] + [blocker]
    reports, errors = evaluate_power_corridors(moved, circ_vert, catalog)
    left = next(r for r in reports if r.rail_net == "+5V_SERVO_L")
    assert not left.passed and left.min_width_mm == pytest.approx(1.0)
    assert "POWER_CORRIDOR_BLOCKED" in _codes(errors)


def test_mounting_hole_drill_bounds_and_keepout_scaling(catalog, kin, circ_vert, pcb_vert) -> None:
    with pytest.raises(ValidationError):
        PcbFormInput(mounting_hole_dia_mm=4.5)
    assert all(h.keepout_radius_mm == pytest.approx(2.8) for h in pcb_vert.mounting_holes)
    res = solve_pcb_form(PcbFormInput(mounting_hole_dia_mm=3.2), kin, circ_vert, catalog)
    assert _errors(res) == [], res.errors
    assert res.mounting_holes and all(h.drill_mm == 3.2 for h in res.mounting_holes)
    assert all(h.keepout_radius_mm == pytest.approx(3.05) for h in res.mounting_holes)
    # Parts clear the larger keepout.
    assert check_courtyards(res, catalog) == []


def test_courtyard_checks_flag_overlap_out_of_board_and_hole_in_antenna(pcb_vert, catalog) -> None:
    assert check_courtyards(pcb_vert, catalog) == []
    bad = pcb_vert.model_copy(deep=True)
    a, b = bad.placements[-1], bad.placements[-2]
    b.courtyard_board_mm = a.courtyard_board_mm
    assert "COURTYARD_OVERLAP" in _codes(check_courtyards(bad, catalog))

    out = pcb_vert.model_copy(deep=True)
    p = next(q for q in out.placements if q.local_ref == "C_PCA_100N")
    x0, y0, x1, y1 = p.courtyard_board_mm
    p.courtyard_board_mm = (-1.0, y0, x1 - x0 - 1.0, y1)
    assert "OUT_OF_BOARD" in _codes(check_courtyards(out, catalog))

    hole = pcb_vert.model_copy(deep=True)
    hole.mounting_holes[2].x_mm = hole.board_length_mm - 4.0
    hole.mounting_holes[3].x_mm = hole.board_length_mm - 4.0
    assert "COURTYARD_OVERLAP" in _codes(check_courtyards(hole, catalog))


def test_pca9685_rotation_is_minimum_crossing_and_deterministic(catalog, kin, circ_vert, pcb_vert) -> None:
    again = solve_pcb_form(PcbFormInput(), kin, circ_vert, catalog)
    assert again.model_dump() == pcb_vert.model_dump()
    assert pcb_vert.pca9685_rotation_deg in {0.0, 90.0, 180.0, 270.0}
    assert pcb_vert.ratsnest_crossings >= 0
    pca = _by_local(pcb_vert, "U_PCA")[0]
    assert pca.rotation_deg == pcb_vert.pca9685_rotation_deg
    assert pca.zone == "interior:pca9685"
    # Re-count the 8 LEDn -> header PWM lines with the PCA9685 turned in place: the stored
    # rotation is the minimum and the rotation genuinely matters on this layout.
    from yuanmeng_mcp.solvers import pcb_form as pf

    comp = next(c for c in circ_vert.components if c.refdes == pca.refdes)
    spec = catalog.get_component(comp.component_id)
    part = pf._Part(comp, spec, catalog.get_footprint(spec.kicad_footprint_ref))
    placed = {p.refdes: p for p in pcb_vert.placements}
    banks = {p.refdes for p in pcb_vert.placements if p.local_ref.startswith("J_SRV")}
    cx = (pca.courtyard_board_mm[0] + pca.courtyard_board_mm[2]) / 2
    cy = (pca.courtyard_board_mm[1] + pca.courtyard_board_mm[3]) / 2
    counts = {}
    for rot in (0.0, 90.0, 180.0, 270.0):
        a = footprint_board_aabb(part.fp, 0.0, 0.0, rot)
        cand = pf._place_at(part, cx - (a[2] - a[0]) / 2, cy - (a[3] - a[1]) / 2, rot, "x")
        segs = pf._pca_segments(part, cand.x_mm, cand.y_mm, rot, pf._Netlist(circ_vert), banks,
                                placed, catalog)
        assert len(segs) == 8
        counts[rot] = count_segment_crossings(segs)
    assert pcb_vert.ratsnest_crossings == counts[pcb_vert.pca9685_rotation_deg] == min(counts.values())
    assert len(set(counts.values())) > 1


def test_count_segment_crossings() -> None:
    cross = [((0.0, 0.0), (2.0, 2.0)), ((0.0, 2.0), (2.0, 0.0))]
    assert count_segment_crossings(cross) == 1
    parallel = [((0.0, 0.0), (2.0, 0.0)), ((0.0, 1.0), (2.0, 1.0)), ((0.0, 2.0), (2.0, 2.0))]
    assert count_segment_crossings(parallel) == 0
    shared_end = [((0.0, 0.0), (1.0, 1.0)), ((1.0, 1.0), (2.0, 0.0))]
    assert count_segment_crossings(shared_end) == 0


def test_density_warning_on_tiny_board(catalog, kin, circ_vert) -> None:
    res = solve_pcb_form(
        PcbFormInput(board_length_mm=60.0, board_width_mm=30.0), kin, circ_vert, catalog
    )
    assert "PCB_PACKING_FAILED" in _codes(res.errors) or "PCB_DENSITY_HIGH" in _codes(res.warnings)
    assert "PCB_DENSITY_HIGH" in _codes(res.warnings)
    assert res.courtyard_area_ratio == pytest.approx(
        60.0 * 30.0 / sum((p[2] - p[0]) * (p[3] - p[1]) for p in _all_occupancy(catalog, circ_vert))
    )


def _all_occupancy(catalog, circuit) -> list:
    out = []
    for c in circuit.components:
        fp = catalog.get_footprint(catalog.get_component(c.component_id).kicad_footprint_ref)
        out.append(footprint_board_aabb(fp, 0.0, 0.0, 0.0))
    return out


def test_default_density_ratio_and_no_warning(pcb_vert) -> None:
    assert pcb_vert.target_layers == 2
    assert pcb_vert.courtyard_area_ratio >= 2.0
    assert "PCB_DENSITY_HIGH" not in _codes(pcb_vert.warnings)


def test_density_warning_suggests_four_layers(pcb_ra) -> None:
    # Right-angle headers have much larger courtyards: ratio < 2.0 on the 2-layer default.
    warn = next(w for w in pcb_ra.warnings if w.code == "PCB_DENSITY_HIGH")
    assert pcb_ra.courtyard_area_ratio < 2.0
    assert warn.severity == "warning" and "target_layers=4" in (warn.suggestion or "")


def test_crowded_rear_edge_reports_instead_of_raising(catalog, kin, circ_vert) -> None:
    res = solve_pcb_form(PcbFormInput(board_width_mm=30.0), kin, circ_vert, catalog)
    assert "EDGE_PARTS_CROWDED" in _codes(res.warnings)
    assert _errors(res), "a 30 mm wide board cannot hold the default layout"
    assert res.placements == []
    assert _codes(res.errors) & {"OUT_OF_BOARD", "COURTYARD_OVERLAP", "PCB_PACKING_FAILED"}


def test_packing_failure_names_unplaced_refdes(catalog, kin, circ_vert) -> None:
    res = solve_pcb_form(
        PcbFormInput(board_length_mm=60.0, board_width_mm=30.0), kin, circ_vert, catalog
    )
    failed = next(e for e in res.errors if e.code == "PCB_PACKING_FAILED")
    refs = {c.refdes for c in circ_vert.components}
    named = {tok.strip(".,") for tok in failed.message.split()} & refs
    assert named and res.placements == []


def test_bulk_caps_border_their_corridor(pcb_vert, pcb_ra) -> None:
    for res in (pcb_vert, pcb_ra):
        for rail, cap_ref in (("+5V_SERVO_L", "C_OUT_SOLID_L"), ("+5V_SERVO_R", "C_OUT_SOLID_R")):
            rep = next(r for r in res.power_corridors if r.rail_net == rail)
            cap = _by_local(res, cap_ref)[0].courtyard_board_mm
            x0, y0, x1, y1 = rep.corridor_rect_mm
            assert x0 - _TOL <= (cap[0] + cap[2]) / 2 <= x1 + _TOL
            # The cap's courtyard touches the corridor strip (no part can sit in between).
            assert min(abs(cap[3] - y0), abs(cap[1] - y1)) <= 0.01, (rail, cap, rep)
