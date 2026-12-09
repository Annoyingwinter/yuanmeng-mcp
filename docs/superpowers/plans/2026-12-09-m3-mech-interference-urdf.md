# M3 3D Mechanical Assembly, Transition-Path Interference & URDF Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build and verify Milestone M3 of `yuanmeng_mcp`: fix the `conn_xt30pw_m` catalog height prerequisite, then implement `mech_assembly_build`, which generates parametric `build123d` chassis (`body_bottom`/`body_top` with PCB standoffs, battery bay, hip pockets, `>= 9.5×4.5 mm` wire-routing slots, and automatic PCB edge cutouts) and 4 legs, runs two-stage accelerated 3D interference checks across 4 preset poses and sampled transition paths (`<= 30 s`), computes exact PLA + component 3D CoM, and exports STL/GLB/STEP meshes, `assembly_manifest.json`, `interference_report.json`, and validated `robot.urdf`.

**Architecture:** Mechanical solving is split into four focused modules: `solvers/mech_geometry.py` resolves dimensions/frames and constructs parametric `build123d` solids in the ROS/URDF right-handed `base_link` frame; `solvers/mech_interference.py` runs pure-Python AABB broad-phase screening followed by OCC exact boolean intersection (`> 0.5 mm³`) across static, 4-pose, and transition-path frames plus exact 3D CoM; `exporters/urdf.py` and `exporters/mech_export.py` emit and validate `robot.urdf`, `assembly_manifest.json`, `interference_report.json`, and STL/GLB/STEP files; `solvers/mech_assembly.py` orchestrates upstream guards and diagnostics, wired into `YuanmengService.mech_assembly_build` with atomic staging swaps and a service-level thread lock.

**Tech Stack:** Python 3.11+ (dev `.venv` 3.14, Windows 11), `pydantic>=2.9`, `mcp>=2.3`, `build123d>=0.14.0` (`cadquery-ocp-novtk`, lazy-imported only inside mechanical/3D code), Python stdlib `xml.etree.ElementTree`, `pytest>=8.0`. Zero KiCad, zero Java, zero AGPL.

**Spec:** `docs/superpowers/specs/2026-12-06-ai-hardware-platform-prototype-design.md` (§2.1, §3.1, §4.3, §5.2, §5.3, §6.5, §7.1, §8, §9). Predecessors: M1 (`2026-12-06-m1-core-circuit-loop.md`, merged) and M2 (`2026-12-08-m2-pcb-form-and-kicad-export.md`, merged; review notes in `.superpowers/reviews/2026-12-09-m2-final-review.md`).

---

## Global Constraints

- **Platform & dependencies:** Windows 11 first, macOS/Linux compatible; Python `>= 3.11`; `uv`/`uvx`; run tests with `uv run --no-sync pytest -v` when the MCP server binary is open on Windows. Zero KiCad, zero Java, zero AGPL (`easyeda2kicad` forbidden).
- **stdout isolation:** MCP JSON-RPC owns `stdout`; rely on `mcp>=2.3` `stdio_server` fd-level diversion. Never import `build123d`/`OCP` at module import time of `server.py` — import lazily inside mechanical geometry/export functions.
- **Encoding:** explicit `encoding="utf-8"` on every text file read/write.
- **Coordinate frame (ROS/URDF right-handed, consistent across CAD, interference, manifest, and URDF):** `+X` front, `+Y` left, `+Z` up; `base_link` origin `(0, 0, 0)` lies at the chassis X/Y center on the hip-joint axis plane (`Z = 0`). All joint rotations follow strict right-hand Rodrigues rotation around `joint.axis` (for `axis = (0, 1, 0)`, `bd.Rotation(0, angle_deg, 0)` maps `(0, 0, -L)` to `(-L * sin(angle), 0, -L * cos(angle))`).
- **PCB-to-`base_link` mapping:** Pure translation `(x_pcb_origin, -W_b / 2, z_pcb_bottom)` with zero rotation (board `+X/+Y/+Z` aligns with `base_link` `+X/+Y/+Z`). `z_bottom_outer = -14.0 mm`; `z_floor_top = z_bottom_outer + wall_thickness_mm`; battery sits on `z_floor_top`; `z_pcb_bottom = z_floor_top + battery.dims_mm[2] + 1.0`. Default `x_pcb_origin = -L_b / 2`, shifted within `[inner_x_min + clearance_mm, inner_x_max - 4.0 - L_b]` only when needed to center side `edge_outward` servo keepouts cleanly between the front and rear hip servo pockets.
- **Leg lateral stacking (`base_link` Y):** Chassis outer walls at `±outer_width_mm / 2`; `{leg}_thigh_link` runs outboard of the chassis wall at `|Y| ∈ [outer_width_mm / 2 + clearance_mm, outer_width_mm / 2 + clearance_mm + 7.0]`; `{leg}_shin_link` runs inboard under the chassis skirt at `|Y| ∈ [outer_width_mm / 2 - clearance_mm - 6.0, outer_width_mm / 2 - clearance_mm]` (separated from its parent thigh by `2 * clearance_mm` so knee rotation has zero false self-collision, while same-side legs share Y planes and upward shin intrusion collides with `body_bottom`).
- **FDM printability & openings:** `wall_thickness_mm >= 2.0`, `clearance_mm ∈ [0.20, 0.50]` (default `0.30`), 4 hip wire-routing slots net aperture `>= 9.5 × 4.5 mm` (default `10.0 × 5.0 mm`), lid internal clearance `>= 1.5 mm` above tallest internal part and mating keepout when `target_body_height_mm is None`.
- **Interference & performance:** Broad-phase AABB screening in pure Python + narrow-phase OCC exact boolean intersection (`a & b`, volume threshold `> 0.5 mm³`). Transition paths sampled with `transition_step_deg` (`1.0–15.0°`, default `8.0°`). Full `mech_assembly_build` runtime target `<= 30 s`.
- **Exact mass & URDF units:** PLA density `1.24 g/cm³` (`0.00124 g/mm³`) on printed B-Rep solids + catalog actuator/battery masses + `28.0 g` PCB/electronics mass. Printed STL/GLB meshes are in **millimeters** (1:1 for FDM slicers); `robot.urdf` uses ROS SI units (meters, radians, kg, N·m) and references STL meshes with `scale="0.001 0.001 0.001"`.
- **Disclosure:** Every `mech_assembly_build` response carries the upstream `verification_banner` (`vendor_ref_pending_ee_review`) and `kicad_pcb_disclaimer` when summarizing project readiness.

## Review Focus

1. **Upstream stage guard on both parents (Tasks 5 & 6):** Calling `mech_assembly_build` when either `kinematics_power` or `pcb_form` is `empty`, `stale`, or `failed` must return `UPSTREAM_STAGE_INVALID` naming the offending stage(s) without overwriting or bumping an existing `mech_assembly` stage.
2. **Hard lid height cap & right-angle recovery loop (Tasks 1, 2, 3, 5, 6):** With `conn_xt30pw_m` fixed to `5.2 mm` (`5.5 mm` keepout), `mech_assembly_build(target_body_height_mm=35.0)` on vertical headers must detect real OCC collision (`> 0.5 mm³`) between `body_top` and the Dupont `+Z` keepouts plus `LID_CLEARANCE_INSUFFICIENT` / `INTERFERENCE_DETECTED` (suggesting `"right_angle"`), and switching `header_orientation="right_angle"` and re-running `circuit → pcb_form → mech_assembly(target_body_height_mm=35.0)` must pass with zero collisions.
3. **Endpoints-clear mid-transition collision & 30 s budget (Tasks 3 & 6):** A trajectory with zero endpoint collisions (`fl=(-37,-63), rl=(-14,-86)` → `fl=(11,103), rl=(-13,-46)`) must report collision frames in `interference_report.json["transitions"]` with `volume_mm3 > 0.5`; broad-phase must prune the majority of pairs (`narrow_phase_pairs < broad_phase_pairs`); full `mech_assembly_build` must finish in `<= 30 s`.
4. **Atomic subdirectory export & non-ASCII Windows paths (Tasks 4 & 6):** Exporting to a Chinese path (`圆梦测试`) must succeed via ASCII temp fallback; any STL/GLB/STEP writer returning `False` or raising must leave prior `artifacts/mech/` untouched and save `mech_assembly` as `failed` with `EXPORT_FAILED`.
5. **USB-C port cutout linkage & live Windows `stdio` purity (Tasks 2 & 6):** Moving `usb_c` from `rear_center` to `rear_right` stales `mech_assembly` and shifts the boolean cutout opening in `body_bottom`/`body_top`; live Windows `stdio` subprocess execution without `PYTHONUTF8=1` emits strictly JSON-RPC lines on `stdout`.

---

## File Structure

```text
README.md                                             # Modify (T6): M3 mech_assembly_build, URDF & 30s budget
src/yuanmeng_mcp/
├── catalog/data/components.json                      # Modify (T1): fix conn_xt30pw_m height 14.0 -> 5.2/5.5 mm
├── exporters/pcb_3d.py                               # Modify (T1): keep RA header pins inside courtyard (m4)
├── exporters/urdf.py                                 # Create (T4): export_urdf, validate_urdf
├── exporters/mech_export.py                          # Create (T4): STL/GLB/STEP export + assembly_manifest.json
├── solvers/mech_geometry.py                          # Create (T2): MechAssemblyInput, dimensions, build123d solids
├── solvers/mech_interference.py                      # Create (T3): broad/narrow-phase collision + exact 3D CoM
├── solvers/mech_assembly.py                          # Create (T5): upstream guards, orchestration, diagnostics
├── workflow/workflow_guide.md                        # Modify (T6): add mech_assembly_build & height self-repair
└── server.py                                         # Modify (T1, T6): threading.Lock (T1); mech_assembly_build tool (T6)
tests/
├── test_pcb_3d_exporter.py                           # Modify (T1): strict res_ra.max_z_mm < res_vert.max_z_mm
├── test_mech_geometry.py                             # Create (T2): enclosure, slots, cutouts, lid height, legs
├── test_mech_interference.py                         # Create (T3): static lid hit, RA fix, mid-transition hit, CoM
├── test_mech_exporters.py                            # Create (T4): STL/GLB/STEP, non-ASCII, URDF validator, manifest
├── test_mech_assembly_solver.py                      # Create (T5): upstream guards, E2E solver diagnostics
└── test_mcp_server_e2e.py                            # Modify (T6): M1->M2->M3 linkage, atomic rollback, live stdio
```

---

### Task 1: Fix `conn_xt30pw_m` Datasheet Height, RA Header 3D Pins & Service Lock

**Files:**
- Modify: `src/yuanmeng_mcp/catalog/data/components.json:613-635`
- Modify: `src/yuanmeng_mcp/exporters/pcb_3d.py:17-25,53-74`
- Modify: `src/yuanmeng_mcp/server.py:251-260,290-570`
- Test: `tests/test_pcb_3d_exporter.py`

**Interfaces:**
- Consumes: `CatalogRepository.load_default()`, `PcbFormResult`, `export_pcb_3d`.
- Produces: Corrected `conn_xt30pw_m` (`courtyard_mm=[14.3, 15.85, 5.2]`, `mating_keepout_mm.plug_box_mm=[13.5, 18.0, 5.5]`, TME datasheet URL `https://www.tme.eu/Document/6eb2005a51a52592b3f19e8a450c54c8/XT30PW-M.pdf`), right-angle header 3D pins kept within board footprint bounds, and `YuanmengService._lock` (`threading.Lock`) serializing mutating stage calls (`kinematics_and_power_solve`, `circuit_compose`, `pcb_form_solve`).

- [ ] **Step 1: Write failing tests for XT30 height, strict `res_ra.max_z_mm < res_vert.max_z_mm`, RA pin bounds, and service lock**

Add to `tests/test_pcb_3d_exporter.py`:

```python
def test_xt30_datasheet_height_and_strict_ra_z_reduction(catalog, pcb_vert, pcb_ra, tmp_path: Path):
    xt30 = catalog.get_component("conn_xt30pw_m")
    assert xt30.courtyard_mm[2] == pytest.approx(5.2)
    assert xt30.mating_keepout_mm is not None
    assert xt30.mating_keepout_mm["plug_box_mm"][2] == pytest.approx(5.5)

    res_vert = export_pcb_3d(pcb_vert, tmp_path / "v_strict")
    res_ra = export_pcb_3d(pcb_ra, tmp_path / "r_strict")
    assert res_ra.header_max_z_mm < res_vert.header_max_z_mm
    assert res_ra.max_z_mm < res_vert.max_z_mm
    # Right-angle header pins stay inside the board footprint (no 6 mm overhang past outline).
    assert res_ra.overall_bbox_mm[1] <= pcb_ra.board_width_mm + 0.5
```

And assert `isinstance(YuanmengService(tmp_path)._lock, type(threading.Lock()))`.

- [ ] **Step 2: Run test to verify it fails**

Run: `uv run --no-sync pytest tests/test_pcb_3d_exporter.py -v`
Expected: FAIL because `conn_xt30pw_m.courtyard_mm[2]` is `14.0`, `res_ra.max_z_mm == res_vert.max_z_mm`, and `res_ra.overall_bbox_mm[1]` exceeds `board_width_mm + 0.5` due to the 6 mm pin overhang.

- [ ] **Step 3: Apply the catalog, `pcb_3d.py`, and `server.py` fixes**

1. In `src/yuanmeng_mcp/catalog/data/components.json`, update `conn_xt30pw_m`:
   - `courtyard_mm`: `[14.3, 15.85, 5.2]`
   - `mating_keepout_mm.plug_box_mm`: `[13.5, 18.0, 5.5]`
   - `datasheet_url`: `"https://www.tme.eu/Document/6eb2005a51a52592b3f19e8a450c54c8/XT30PW-M.pdf"` (matching the URL cited in vendored `AMASS_XT30PW-M_1x02_P2.50mm_Horizontal.kicad_mod`).
2. In `src/yuanmeng_mcp/exporters/pcb_3d.py`:
   - In `_build_part` for `_is_header(p) and _is_ra(p)`: split the `12.35 mm` courtyard along its perpendicular axis into a `2.5 mm` plastic insulator block (inboard end) and horizontal `0.64 mm` pins extending from the plastic block to the outer edge of the courtyard (so all pins lie strictly inside `[x0, x1] × [y0, y1]`).
   - Update the stale comment on `Pcb3DExportResult.header_max_z_mm` and in `tests/test_pcb_3d_exporter.py::test_right_angle_lowers_max_z` (upgrade `<=` to `<`).
3. In `src/yuanmeng_mcp/server.py`:
   - Add `self._lock = threading.Lock()` in `YuanmengService.__init__` and acquire `with self._lock:` around the store-touching bodies of `kinematics_and_power_solve`, `circuit_compose`, and `pcb_form_solve`.

- [ ] **Step 4: Run full test suite to verify zero regressions**

Run: `uv run --no-sync pytest -v`
Expected: All existing + new tests PASS (96+ passed).

- [ ] **Step 5: Commit**

```bash
git add src/yuanmeng_mcp/catalog/data/components.json src/yuanmeng_mcp/exporters/pcb_3d.py src/yuanmeng_mcp/server.py tests/test_pcb_3d_exporter.py
git commit -m "fix(m3-prep): correct XT30PW-M datasheet height, RA header 3D pin bounds, and add service lock"
```

---

### Task 2: Mechanical Frame, Parametric Enclosure & Leg CAD Builder (`solvers/mech_geometry.py`)

**Files:**
- Create: `src/yuanmeng_mcp/solvers/mech_geometry.py`
- Test: `tests/test_mech_geometry.py`

**Interfaces:**
- Consumes: `KinematicsPowerResult` (`solvers/kinematics.py`), `PcbFormResult` (`solvers/pcb_form.py`), `CatalogRepository` (`catalog/loader.py`).
- Produces:
  - `MechAssemblyInput(BaseModel)`: `wall_thickness_mm: float = Field(default=2.0, ge=2.0, le=6.0, allow_inf_nan=False)`, `clearance_mm: float = Field(default=0.30, ge=0.20, le=0.50, allow_inf_nan=False)`, `target_body_height_mm: float | None = Field(default=None, gt=0.0, allow_inf_nan=False)`, `wire_slot_width_mm: float = Field(default=10.0, ge=9.5, le=20.0, allow_inf_nan=False)`, `wire_slot_height_mm: float = Field(default=5.0, ge=4.5, le=12.0, allow_inf_nan=False)`, `transition_step_deg: float = Field(default=8.0, ge=1.0, le=15.0, allow_inf_nan=False)`.
  - `WireSlotSpec(BaseModel)`: `id: str`, `leg: str`, `center_xyz_mm: tuple[float, float, float]`, `aperture_mm: tuple[float, float]` (`width, height`).
  - `PortCutoutSpec(BaseModel)`: `refdes: str`, `local_ref: str`, `edge: str`, `min_xyz_mm: tuple[float, float, float]`, `max_xyz_mm: tuple[float, float, float]`.
  - `RobotKeepoutBox(BaseModel)`: `refdes: str`, `label: str`, `direction: Literal["+Z", "edge_outward"]`, `min_xyz_mm: tuple[float, float, float]`, `max_xyz_mm: tuple[float, float, float]`.
  - `MechDimensions(BaseModel)`: `outer_length_mm`, `outer_width_mm`, `total_height_mm`, `auto_height_mm`, `z_bottom_outer_mm`, `z_floor_top_mm`, `z_pcb_bottom_mm`, `z_pcb_top_mm`, `z_split_mm`, `z_lid_inner_mm`, `z_top_outer_mm`, `pcb_origin_xyz_mm: tuple[float, float, float]`, `lid_clearance_mm: float`, `max_internal_top_z_mm: float`, `wire_slots: list[WireSlotSpec]`, `port_cutouts: list[PortCutoutSpec]`, `keepouts_robot_mm: list[RobotKeepoutBox]`.
  - `@dataclass class MechScene`: `dimensions: MechDimensions`, `body_bottom: Any`, `body_top: Any`, `battery: Any`, `pcb_envelope: Any`, `hip_servos: dict[str, Any]` (keyed by `fl`/`fr`/`rl`/`rr`), `thigh_links: dict[str, Any]` (in each thigh link's local joint frame!), `shin_links: dict[str, Any]` (in each shin link's local joint frame!), `keepout_solids: dict[str, Any]` (keyed by `refdes`, in `base_link` frame), `pcb_part_solids: dict[str, Any]` (keyed by `refdes`, in `base_link` frame), `servo_mesh_local: Any` (canonical micro-servo solid centered at origin for mesh export).
  - `resolve_mech_dimensions(inp: MechAssemblyInput, kinematics: KinematicsPowerResult, pcb: PcbFormResult, catalog: CatalogRepository) -> MechDimensions`
  - `build_mech_scene(inp: MechAssemblyInput, kinematics: KinematicsPowerResult, pcb: PcbFormResult, catalog: CatalogRepository) -> MechScene`

- [ ] **Step 1: Write failing tests in `tests/test_mech_geometry.py`**

Write tests verifying:
1. `test_auto_height_clears_keepouts_and_drops_for_right_angle(kin, pcb_vert, pcb_ra, catalog)`:
   - `dims_vert = resolve_mech_dimensions(MechAssemblyInput(), kin, pcb_vert, catalog)`
   - `dims_ra = resolve_mech_dimensions(MechAssemblyInput(), kin, pcb_ra, catalog)`
   - `assert dims_vert.lid_clearance_mm >= 1.5 - 1e-6`
   - `assert dims_ra.lid_clearance_mm >= 1.5 - 1e-6`
   - `assert dims_ra.total_height_mm < dims_vert.total_height_mm` (vertical ~38.1 mm driven by 15 mm Dupont `+Z` plug vs right-angle ~34.5 mm driven by `min_height_mm`)
2. `test_hard_target_body_height_caps_lid_and_reduces_clearance(kin, pcb_vert, pcb_ra, catalog)`:
   - `dims_low_vert = resolve_mech_dimensions(MechAssemblyInput(target_body_height_mm=35.0), kin, pcb_vert, catalog)`
   - `dims_low_ra = resolve_mech_dimensions(MechAssemblyInput(target_body_height_mm=35.0), kin, pcb_ra, catalog)`
   - `assert dims_low_vert.total_height_mm == pytest.approx(35.0)`
   - `assert dims_low_vert.lid_clearance_mm < 0.0` (lid inner ceiling dips below vertical Dupont keepout top!)
   - `assert dims_low_ra.lid_clearance_mm >= 1.5`
3. `test_build_mech_scene_creates_valid_solids_wire_slots_and_cutouts(kin, pcb_vert, catalog)`:
   - `scene = build_mech_scene(MechAssemblyInput(), kin, pcb_vert, catalog)`
   - All solids (`body_bottom`, `body_top`, `battery`, 4 `hip_servos`, 4 `thigh_links`, 4 `shin_links`) have positive `.volume`.
   - `len(scene.dimensions.wire_slots) == 4`, every slot `aperture_mm[0] >= 9.5` and `aperture_mm[1] >= 4.5`; probing a `9.5 × 4.5 mm` test gauge box through each wire slot in `body_bottom` has boolean intersection volume `< 0.01 mm³` (proves the slot is physically cut through the wall!).
   - Probing a test plug box through the `J_USBC` port cutout in `body_bottom` and `body_top` has boolean intersection volume `< 0.01 mm³` (proves real boolean port cutout!).
   - `body_bottom & body_top` has intersection volume `< 0.01 mm³`.
4. `test_usbc_slot_move_shifts_enclosure_cutout(kin, circ_vert, catalog)`:
   - Solve `pcb_center = solve_pcb_form(PcbFormInput(), kin, circ_vert, catalog)` and `pcb_right = solve_pcb_form(PcbFormInput(edge_assignments={"usb_c": "rear_right", "battery_conn": "rear_center"}), kin, circ_vert, catalog)`.
   - Build both scenes; verify the `J_USBC` `PortCutoutSpec` Y-center shifts by `> 5.0 mm` and the new cutout opening in `body_bottom`/`body_top` is physically open (`vol < 0.01 mm³`) while the old wall region is closed.
5. `test_invalid_fdm_params_rejected()`:
   - `wall_thickness_mm=1.5` (`< 2.0`), `wire_slot_width_mm=8.0` (`< 9.5`), `wire_slot_height_mm=3.0` (`< 4.5`), `clearance_mm=0.1`, `target_body_height_mm=-5.0`, `target_body_height_mm=float("nan")` all raise `ValidationError`.

- [ ] **Step 2: Run test to verify it fails**

Run: `uv run --no-sync pytest tests/test_mech_geometry.py -v`
Expected: FAIL with `ModuleNotFoundError: No module named 'yuanmeng_mcp.solvers.mech_geometry'`.

- [ ] **Step 3: Implement `src/yuanmeng_mcp/solvers/mech_geometry.py`**

Implement `MechAssemblyInput`, dimension models, `resolve_mech_dimensions`, and `build_mech_scene` with lazy `import build123d as bd` inside `build_mech_scene`:
- **Dimension derivation (`resolve_mech_dimensions`)**:
  - `z_bottom_outer_mm = -14.0`, `z_floor_top_mm = z_bottom_outer_mm + wall`, `z_pcb_bottom_mm = z_floor_top_mm + battery.dims_mm[2] + 1.0`, `z_pcb_top_mm = z_pcb_bottom_mm + pcb.board_thickness_mm`.
  - Compute `x_pcb_origin`: default `-pcb.board_length_mm / 2.0`. Inspect all `edge_outward` mating keepouts on left/right sides (where `min_y < 0` or `max_y > W_b`): if any such keepout's X span would intrude into `[±hx - servo_l/2 - clearance, ±hx + servo_l/2 + clearance]`, shift `x_pcb_origin` to `-0.5 * (min_bank_x + max_bank_x)` clamped to `[-(outer_l/2 - wall - clearance), (outer_l/2 - wall - 4.0) - pcb.board_length_mm]`. `y_pcb_origin = -pcb.board_width_mm / 2.0`.
  - Map every `pcb.mating_keepouts` box to `base_link` (`keepouts_robot_mm`).
  - `max_part_top_z = z_pcb_bottom_mm + max((p.height_mm + pcb.board_thickness_mm for p in pcb.placements), default=pcb.board_thickness_mm)`.
  - `max_keepout_top_z = max((k.max_xyz_mm[2] for k in keepouts_robot_mm), default=z_pcb_top_mm)`.
  - `max_servo_top_z = z_floor_top_mm + actuator.body_dims_mm[2]`.
  - `max_internal_top_z = max(max_part_top_z, max_keepout_top_z, max_servo_top_z)`.
  - `auto_height_mm = round(max(kinematics.body_envelope.min_height_mm, (max_internal_top_z - z_bottom_outer_mm) + 1.5 + wall), 3)`.
  - `total_height_mm = round(inp.target_body_height_mm, 3) if inp.target_body_height_mm is not None else auto_height_mm`.
  - `z_top_outer_mm = z_bottom_outer_mm + total_height_mm`, `z_lid_inner_mm = z_top_outer_mm - wall`.
  - `z_split_mm = min(z_pcb_top_mm + 1.0, z_lid_inner_mm - max(1.0, wall))` (fallback `z_bottom_outer_mm + total_height_mm * 0.5` if `target_body_height_mm` is pathologically small).
  - `lid_clearance_mm = round(z_lid_inner_mm - max_internal_top_z, 3)`.
  - Compute `port_cutouts` for all `edge_outward` rear/front connectors (e.g., `J_USBC`, `SW_PWR`, `J_BAT` when `edge_outward`): punch from the connector's board-edge face straight out past the outer wall (`±(outer_l/2 + 2.0)`), expanded in Y and Z by `clearance_mm + 0.3` (clamped vertically above `z_floor_top_mm`).
  - Compute 4 `wire_slots` near each hip servo bay (`fl`/`fr`/`rl`/`rr`): placed along the side wall inboard of each hip servo (`X = sx * (hx - servo_l/2 - wire_slot_width/2 - 1.5)`, `Y = sy * (outer_w/2)`, `Z = z_split_mm - wire_slot_height/2 - 0.5`) with net aperture `(inp.wire_slot_width_mm, inp.wire_slot_height_mm)` (`>= 9.5 × 4.5 mm`).
- **Parametric `build123d` geometry (`build_mech_scene`)**:
  - `body_bottom`: outer rounded box `outer_l × outer_w × (z_split - z_bottom_outer)` minus inner cavity `(outer_l - 2*wall) × (outer_w - 2*wall)` above `z_floor_top`, plus 4 hollow cylindrical PCB standoffs at `pcb.mounting_holes` (`r_out = drill/2 + 1.4`, `r_in = drill/2`, `Z ∈ [z_floor_top, z_pcb_bottom]`), plus battery side retaining rails (`3 mm` tall, `wall` thick, `clearance_mm` clear of battery), minus 4 hip shaft holes (`Ø 7.0 mm` at `(±hx, ±outer_w/2, 0)`), minus 4 `wire_slots` through-cutouts, minus all `port_cutouts`.
  - `body_top`: outer rounded lid `outer_l × outer_w × (z_top_outer - z_split)` minus inner cavity `(outer_l - 2*wall) × (outer_w - 2*wall)` below `z_lid_inner`, minus all `port_cutouts`.
  - `battery`, `hip_servos` (4 boxes of `actuator.body_dims_mm` centered at `(sx*hx, sy*hy)` resting on `z_floor_top`), `keepout_solids`, and `pcb_part_solids` (bounding solids for each placed component on PCB top).
  - `{leg}_thigh_link` (in local joint frame, hip `(0,0,0)` to knee `(0,0,-L_thigh)`): stadium/capsule beam (`13.0 mm` width in X, `7.0 mm` thick in Y at `y_local` outboard of `outer_w/2 - hy + clearance_mm`, rounded ends `R = 6.5 mm`, plus `Ø 4.0 mm` hip/knee bore holes).
  - `{leg}_shin_link` (in local joint frame, knee `(0,0,0)` to foot `(0,0,-L_shin)`): tapered stadium beam (`11.0 mm` width at knee tapering to `8.0 mm` rounded foot tip `R = 4.0 mm`, `6.0 mm` thick in Y at `y_local` inboard of `outer_w/2 - hy - clearance_mm`).

- [ ] **Step 4: Run tests to verify they pass**

Run: `uv run --no-sync pytest tests/test_mech_geometry.py -v`
Expected: All 5 tests PASS.

- [ ] **Step 5: Commit**

```bash
git add src/yuanmeng_mcp/solvers/mech_geometry.py tests/test_mech_geometry.py
git commit -m "feat(m3): parametric build123d chassis, wire slots, port cutouts, and leg link builder"
```

---

### Task 3: Two-Stage Accelerated Interference Checker & Exact 3D CoM (`solvers/mech_interference.py`)

**Files:**
- Create: `src/yuanmeng_mcp/solvers/mech_interference.py`
- Test: `tests/test_mech_interference.py`

**Interfaces:**
- Consumes: `MechScene` (`solvers/mech_geometry.py`), `KinematicsPowerResult` (`solvers/kinematics.py`), `CatalogRepository` (`catalog/loader.py`).
- Produces:
  - `PLA_DENSITY_G_PER_CM3 = 1.24`
  - `COLLISION_VOLUME_THRESHOLD_MM3 = 0.5`
  - `CollisionPair(BaseModel)`: `part_a: str`, `part_b: str`, `volume_mm3: float`, `center_xyz_mm: tuple[float, float, float]`
  - `TransitionFrameCollision(BaseModel)`: `from_pose: str`, `to_pose: str`, `frame_index: int`, `t: float`, `joint_angles_deg: dict[str, float]`, `collisions: list[CollisionPair]`
  - `InterferenceStats(BaseModel)`: `total_poses: int`, `total_transition_frames: int`, `broad_phase_pairs: int`, `narrow_phase_pairs: int`, `elapsed_s: float`, `has_collisions: bool`
  - `InterferenceReport(BaseModel)`: `threshold_mm3: float = 0.5`, `static_collisions: list[CollisionPair]`, `poses: dict[str, list[CollisionPair]]`, `transitions: list[TransitionFrameCollision]`, `stats: InterferenceStats`
  - `MassComSummary(BaseModel)`: `pla_density_g_cm3: float = 1.24`, `printed_mass_g: float`, `hardware_mass_g: float`, `total_mass_g: float`, `com_xyz_mm: tuple[float, float, float]`, `com_in_stand_support: bool`, `part_masses_g: dict[str, float]` (keys: `"body_bottom"`, `"body_top"`, `"battery"`, `"pcb"`, `"hip_servos"`, `"knee_servo_each"`, plus all 8 link names `"{leg}_thigh_link"` and `"{leg}_shin_link"`).
  - `compute_link_transforms(joint_tree: list[JointSpec], angles_deg: dict[str, float]) -> dict[str, tuple[tuple[float, float, float], tuple[tuple[float, float, float], ...]]]` (maps each link name to `(translation_mm, 3x3 rotation matrix)` using exact right-hand Rodrigues rotation around `joint.axis`).
  - `run_interference_check(scene: MechScene, kinematics: KinematicsPowerResult, transition_step_deg: float = 8.0) -> InterferenceReport`
  - `compute_exact_com(scene: MechScene, kinematics: KinematicsPowerResult, catalog: CatalogRepository) -> MassComSummary`

- [ ] **Step 1: Write failing tests in `tests/test_mech_interference.py`**

Write tests verifying:
1. `test_default_demo_pet_zero_collisions_and_fast(kin, pcb_vert, pcb_ra, catalog)`:
   - Run `build_mech_scene` + `run_interference_check` for both `pcb_vert` and `pcb_ra` (auto height).
   - `assert not report.stats.has_collisions`
   - `assert report.static_collisions == []`
   - `assert all(cols == [] for cols in report.poses.values())`
   - `assert report.transitions == []`
   - `assert report.stats.total_poses == 4`
   - `assert report.stats.total_transition_frames >= 20`
   - `assert report.stats.narrow_phase_pairs < report.stats.broad_phase_pairs` (proves broad-phase pruning!)
   - `assert report.stats.elapsed_s < 15.0`
2. `test_low_target_height_collides_with_vertical_dupont_and_clears_with_ra(kin, pcb_vert, pcb_ra, catalog)`:
   - `scene_vert = build_mech_scene(MechAssemblyInput(target_body_height_mm=35.0), kin, pcb_vert, catalog)`
   - `rep_vert = run_interference_check(scene_vert, kin)`
   - `assert rep_vert.stats.has_collisions`
   - `assert any(c.part_a == "body_top" and c.part_b.startswith("keepout:") and c.volume_mm3 > 0.5 for c in rep_vert.static_collisions)`
   - `scene_ra = build_mech_scene(MechAssemblyInput(target_body_height_mm=35.0), kin, pcb_ra, catalog)`
   - `rep_ra = run_interference_check(scene_ra, kin)`
   - `assert not rep_ra.stats.has_collisions`
3. `test_mid_transition_collision_detected_when_endpoints_are_clear(kin, pcb_vert, catalog)`:
   - Override `kin_mid = kin.model_copy(update={"poses_deg": ...})` where `max_forward` sets `fl=(-37.0, -63.0), rl=(-14.0, -86.0)` and `max_backward` sets `fl=(11.0, 103.0), rl=(-13.0, -46.0)` (other legs at `stand`), with `transition_pairs=[("max_forward", "max_backward")]`.
   - `rep = run_interference_check(build_mech_scene(MechAssemblyInput(), kin_mid, pcb_vert, catalog), kin_mid, transition_step_deg=8.0)`
   - `assert rep.poses["max_forward"] == []`
   - `assert rep.poses["max_backward"] == []`
   - `assert len(rep.transitions) >= 1`
   - `assert any({c.part_a, c.part_b} == {"fl_shin_link", "rl_shin_link"} and c.volume_mm3 > 0.5 for frame in rep.transitions for c in frame.collisions)`
4. `test_folded_shin_static_pose_collides_with_body_bottom(kin, pcb_vert, catalog)`:
   - Override `crouch` with `fl_hip_joint=65.0, fl_knee_joint=100.0` (folds `fl_shin_link` up into `body_bottom`).
   - `rep = run_interference_check(build_mech_scene(MechAssemblyInput(), kin_bad, pcb_vert, catalog), kin_bad)`
   - `assert any({c.part_a, c.part_b} == {"body_bottom", "fl_shin_link"} and c.volume_mm3 > 0.5 for c in rep.poses["crouch"])`
5. `test_exact_com_uses_pla_density_and_falls_inside_stand_support(kin, pcb_vert, catalog)`:
   - `com = compute_exact_com(build_mech_scene(MechAssemblyInput(), kin, pcb_vert, catalog), kin, catalog)`
   - `assert com.pla_density_g_cm3 == pytest.approx(1.24)`
   - `assert com.printed_mass_g > 20.0`
   - `assert com.hardware_mass_g == pytest.approx(8 * 13.4 + 46.0 + 28.0)`
   - `assert com.total_mass_g == pytest.approx(com.printed_mass_g + com.hardware_mass_g)`
   - `assert com.com_in_stand_support is True`
   - `assert abs(com.com_xyz_mm[0]) < 15.0 and abs(com.com_xyz_mm[1]) < 10.0`

- [ ] **Step 2: Run test to verify it fails**

Run: `uv run --no-sync pytest tests/test_mech_interference.py -v`
Expected: FAIL with `ModuleNotFoundError: No module named 'yuanmeng_mcp.solvers.mech_interference'`.

- [ ] **Step 3: Implement `src/yuanmeng_mcp/solvers/mech_interference.py`**

Key implementation details:
- **Rodrigues FK (`compute_link_transforms`)**: traverse `joint_tree` from `base_link`; for each revolute joint `j`, compute `R_j` via Rodrigues formula around normalized `j.axis` by `math.radians(angles_deg[j.name])`, compose `t_child = t_parent + R_parent @ j.origin_xyz_mm`, `R_child = R_parent @ R_j`.
- **Broad-phase AABB**: precompute each solid's 8 local bounding-box corners once via `shape.bounding_box()`. For any rigid transform `(t, R)`, transform all 8 corners in pure Python to obtain exact world AABB; skip pair unless `min_a[k] < max_b[k] - 1e-6 and min_b[k] < max_a[k] - 1e-6` for all `k in (0, 1, 2)`.
- **Narrow-phase OCC**: build a `bd.Location` from `(t, R)` (for pure Y-axis joints, `bd.Pos(*t) * bd.Rotation(0, total_pitch_deg, 0)`, or general rotation matrix via Euler ZYX from `R`!) and move the cached solid with `solid.moved(loc)` (lazy cache per `(part_name, frame)`). Compute `inter = solid_a & solid_b`; sum `s.volume for s in inter.solids()`; if `vol > COLLISION_VOLUME_THRESHOLD_MM3`, compute volume-weighted centroid and emit `CollisionPair`.
- **Static pairs**: `body_top` vs every `keepout:{refdes}` and `pcb_part:{refdes}`, `body_bottom` vs `body_top`, `body_bottom` vs `battery`, `body_bottom` vs `hip_servo:{leg}`, and `hip_servo:{leg}` vs every `edge_outward` servo `keepout:{refdes}` (left/right side plugs).
- **Dynamic pairs per pose & transition frame**: every moving link (`{leg}_thigh_link`, `{leg}_shin_link`) vs `body_bottom` and `body_top`; plus every leg `i` link vs leg `j` link (`i < j`). Sample each `(from_pose, to_pose)` in `kinematics.transition_pairs` with `n_steps = max(2, math.ceil(max_delta / transition_step_deg))`, evaluating interior frames `frame_index = 1 .. n_steps - 1` (`t = frame_index / n_steps`), recording only frames that have `>= 1` collision in `report.transitions`.
- **Exact 3D CoM (`compute_exact_com`)**: evaluate `stand` pose transforms; compute `mass = solid.volume * (PLA_DENSITY_G_PER_CM3 / 1000.0)` and transformed `solid.center()` for `body_bottom`, `body_top`, 4 thighs, 4 shins; add `battery.mass_g` at battery center, `4 × actuator.mass_g` at hip servo centers, `4 × actuator.mass_g` at knee joint world origins in `stand` pose, and `28.0 g` PCB/electronics mass at PCB envelope center; check `_point_in_support_polygon` against `stand` world foot `(x, y)` points (using exact Rodrigues FK!).

- [ ] **Step 4: Run tests to verify they pass**

Run: `uv run --no-sync pytest tests/test_mech_interference.py -v`
Expected: All 5 tests PASS.

- [ ] **Step 5: Commit**

```bash
git add src/yuanmeng_mcp/solvers/mech_interference.py tests/test_mech_interference.py
git commit -m "feat(m3): two-stage accelerated pose/transition interference checker and exact PLA 3D CoM"
```

---

### Task 4: URDF Exporter + Structural Validator & Mechanical STL/GLB/STEP/Manifest Exporter (`exporters/urdf.py`, `exporters/mech_export.py`)

**Files:**
- Create: `src/yuanmeng_mcp/exporters/urdf.py`
- Create: `src/yuanmeng_mcp/exporters/mech_export.py`
- Test: `tests/test_mech_exporters.py`

**Interfaces:**
- Consumes: `MechScene` (`solvers/mech_geometry.py`), `InterferenceReport`, `MassComSummary` (`solvers/mech_interference.py`), `KinematicsPowerResult` (`solvers/kinematics.py`).
- Produces:
  - `UrdfValidationResult(BaseModel)`: `valid: bool`, `root_link: str | None`, `link_count: int`, `joint_count: int`, `errors: list[str]`
  - `export_urdf(robot_name: str, kinematics: KinematicsPowerResult, com: MassComSummary, output_path: Path) -> Path`
  - `validate_urdf(urdf_path: Path) -> UrdfValidationResult`
  - `BaseLinkPartManifest(BaseModel)`: `id: str`, `label: str`, `mesh_glb: str`, `mesh_stl: str | None`, `color_hex: str`, `explode_vector_mm: tuple[float, float, float]`, `origin_xyz_mm: tuple[float, float, float]`
  - `JointManifest(BaseModel)`: `name: str`, `parent: str`, `child: str`, `origin_xyz_mm: tuple[float, float, float]`, `axis: tuple[float, float, float]`, `limit_deg: tuple[float, float]`, `child_mesh_glb: str`, `child_mesh_stl: str`, `explode_vector_mm: tuple[float, float, float]`
  - `AssemblyManifest(BaseModel)`: `schema_version: str = "1.0"`, `units: str = "mm"`, `robot_name: str`, `body_dims_mm: tuple[float, float, float]`, `base_link_parts: list[BaseLinkPartManifest]`, `joints: list[JointManifest]`, `poses_deg: dict[str, dict[str, float]]`, `transition_pairs: list[tuple[str, str]]`, `com_xyz_mm: tuple[float, float, float]`, `total_mass_g: float`, `mating_keepouts_robot_mm: list[dict[str, Any]]`, `interference_report_path: str = "interference_report.json"`, `urdf_path: str = "robot.urdf"`
  - `export_mech_artifacts(robot_name: str, scene: MechScene, kinematics: KinematicsPowerResult, interference: InterferenceReport, com: MassComSummary, output_dir: Path) -> dict[str, str]`

- [ ] **Step 1: Write failing tests in `tests/test_mech_exporters.py`**

Write tests verifying:
1. `test_export_mech_artifacts_and_non_ascii_path(kin, pcb_vert, catalog, tmp_path)`:
   - Export into `out = tmp_path / "圆梦测试" / "mech"`.
   - Verify `robot.urdf`, `assembly_manifest.json`, `interference_report.json` exist, UTF-8 readable, non-empty.
   - Verify `meshes/` contains both `.stl` and `.glb` (header `b"glTF"`) for `body_bottom`, `body_top`, `battery`, `servo_hip`, and all 8 leg links (`{leg}_thigh_link`, `{leg}_shin_link`).
   - Verify `step/` contains `body_bottom.step`, `body_top.step`, `thigh_link.step`, `shin_link.step`, `robot_assembly.step` (all starting with `b"ISO-10303-21;"`).
   - `val = validate_urdf(out / "robot.urdf")` → `assert val.valid and val.root_link == "base_link" and val.link_count == 9 and val.joint_count == 8 and val.errors == []`.
   - Load `assembly_manifest.json` and confirm `joints` has 8 entries, `base_link_parts` includes `body_bottom`, `body_top`, `battery`, `pcb_assembly` (`../pcb/pcb_assembly.glb`), and `explode_vector_mm` is non-zero for `body_top` (`[0, 0, >0]`).
2. `test_urdf_validator_catches_cycle_missing_mesh_and_bad_limits(tmp_path)`:
   - Feed synthetic broken URDF files (cyclic joints `A -> B -> A`; missing mesh file `meshes/ghost.stl`; inverted joint limits `lower="1.0" upper="-1.0"`) into `validate_urdf` and assert `valid is False` with specific error messages.
3. `test_mech_export_raises_when_glb_writer_returns_false(kin, pcb_vert, catalog, tmp_path, monkeypatch)`:
   - Monkeypatch `build123d.export_gltf` to return `False`; assert `export_mech_artifacts` raises `RuntimeError` mentioning GLB.

- [ ] **Step 2: Run test to verify it fails**

Run: `uv run --no-sync pytest tests/test_mech_exporters.py -v`
Expected: FAIL with `ModuleNotFoundError`.

- [ ] **Step 3: Implement `src/yuanmeng_mcp/exporters/urdf.py` and `src/yuanmeng_mcp/exporters/mech_export.py`**

- In `urdf.py`:
  - Build XML via `xml.etree.ElementTree` (pretty-printed with `ET.indent(root, space="  ")`, UTF-8 declaration).
  - `base_link` carries `<inertial>` (`mass` in kg = `(body_bottom + body_top + battery + 4*hip_servo + pcb) / 1000`, diagonal box inertia `> 0`) and `<visual>`/`<collision>` for `meshes/body_bottom.stl` and `meshes/body_top.stl` with `scale="0.001 0.001 0.001"`.
  - Each leg link (`{leg}_thigh_link`, `{leg}_shin_link`) carries `<inertial>` (`mass` in kg, thigh includes knee servo mass) and `<visual>`/`<collision>` referencing `meshes/{link}.stl` with `scale="0.001 0.001 0.001"`.
  - Each joint converts `origin_xyz_mm` → meters (`/ 1000.0`), `limit_deg` → radians (`math.radians`), `effort` = `kinematics.actuator_torque_kg_cm * 0.0980665` N·m, `velocity="6.0"`.
  - `validate_urdf`: parses XML, verifies single root link (in-degree 0), checks DAG acyclicity & reachability of all links from root, checks `lower < upper` on every revolute joint, checks every `<mass value>` > 0, and resolves every `<mesh filename="...">` relative to `urdf_path.parent` asserting file exists and `st_size > 0`.
- In `mech_export.py`:
  - Use a shared `_export_solid(bd, shape, path, kind)` helper that checks the `bool` return of `bd.export_stl` / `bd.export_gltf(..., binary=True)` / `bd.export_step` and falls back to an ASCII `tempfile.TemporaryDirectory()` + `shutil.move` on direct write failure (Windows non-ASCII path resilience).
  - Export all `meshes/*.stl`, `meshes/*.glb`, `step/*.step`, `robot.urdf`, `interference_report.json`, and `assembly_manifest.json`; call `validate_urdf(output_dir / "robot.urdf")` and raise `RuntimeError` if invalid.
  - Return a flat `dict[str, str]` mapping artifact keys (`robot.urdf`, `assembly_manifest.json`, `interference_report.json`, `meshes_dir`, `step_dir`, `robot_assembly.step`) to absolute string paths.

- [ ] **Step 4: Run tests to verify they pass**

Run: `uv run --no-sync pytest tests/test_mech_exporters.py -v`
Expected: All 3 tests PASS.

- [ ] **Step 5: Commit**

```bash
git add src/yuanmeng_mcp/exporters/urdf.py src/yuanmeng_mcp/exporters/mech_export.py tests/test_mech_exporters.py
git commit -m "feat(m3): URDF exporter with validator and STL/GLB/STEP/manifest mechanical exporter"
```

---

### Task 5: Mechanical Assembly Orchestrator & Upstream Guards (`solvers/mech_assembly.py`)

**Files:**
- Create: `src/yuanmeng_mcp/solvers/mech_assembly.py`
- Test: `tests/test_mech_assembly_solver.py`

**Interfaces:**
- Consumes: `MechAssemblyInput`, `MechDimensions`, `MechScene`, `build_mech_scene` (`solvers/mech_geometry.py`), `InterferenceReport`, `MassComSummary`, `run_interference_check`, `compute_exact_com` (`solvers/mech_interference.py`), `KinematicsPowerResult`, `PcbFormResult`, `StageStatus`, `CatalogRepository`.
- Produces:
  - `MechAssemblyResult(BaseModel)`: `dimensions: MechDimensions | None = None`, `interference: InterferenceReport | None = None`, `mass_com: MassComSummary | None = None`, `verification_banner: str`, `kicad_pcb_disclaimer: str = KICAD_PCB_DISCLAIMER`, `errors: list[DiagnosticItem] = Field(default_factory=list)`, `warnings: list[DiagnosticItem] = Field(default_factory=list)`
  - `solve_mech_assembly(inp: MechAssemblyInput, kinematics: KinematicsPowerResult | None, pcb: PcbFormResult | None, catalog: CatalogRepository, *, kinematics_stage_status: StageStatus = "valid", pcb_stage_status: StageStatus = "valid") -> tuple[MechAssemblyResult, MechScene | None]`

- [ ] **Step 1: Write failing tests in `tests/test_mech_assembly_solver.py`**

Write tests verifying:
1. `test_upstream_guard_rejects_missing_stale_or_failed_kinematics_or_pcb(kin, pcb_vert, catalog)`:
   - Checks all combinations: `kinematics=None`, `kinematics_stage_status="stale"`, `pcb=None`, `pcb_stage_status="failed"`, `pcb_stage_status="stale"`.
   - Every case returns `UPSTREAM_STAGE_INVALID` naming the offending stage(s) and `scene is None`.
2. `test_default_solve_valid_and_reports_wire_slots_and_com(kin, pcb_vert, catalog)`:
   - `res, scene = solve_mech_assembly(MechAssemblyInput(), kin, pcb_vert, catalog)`
   - `assert res.errors == [] and scene is not None`
   - `assert res.dimensions is not None and len(res.dimensions.wire_slots) == 4`
   - `assert res.mass_com is not None and res.mass_com.com_in_stand_support`
   - `assert "vendor_ref_pending_ee_review" in res.verification_banner`
3. `test_tight_lid_clearance_and_hard_collision_diagnostics(kin, pcb_vert, pcb_ra, catalog)`:
   - `target_body_height_mm=37.0` on `pcb_vert` (no solid penetration yet, `< 1.5 mm` lid clearance) → emits `LID_CLEARANCE_INSUFFICIENT` with suggestion naming `"right_angle"` and required height.
   - `target_body_height_mm=35.0` on `pcb_vert` → emits both `LID_CLEARANCE_INSUFFICIENT` and `INTERFERENCE_DETECTED`.
   - `target_body_height_mm=35.0` on `pcb_ra` → `res.errors == []`.
4. `test_mg92b_longer_legs_mech_solve_passes(catalog, tmp_path)`:
   - `KinematicsInput` with `actuator_id="mg92b"`, `thigh_length_mm=60.0`, `shin_length_mm=65.0` → circuit → pcb → `solve_mech_assembly` passes with zero errors (verifies spec §9.1 `MG92B` upgrade linkage!).

- [ ] **Step 2: Run test to verify it fails**

Run: `uv run --no-sync pytest tests/test_mech_assembly_solver.py -v`
Expected: FAIL with `ModuleNotFoundError: No module named 'yuanmeng_mcp.solvers.mech_assembly'`.

- [ ] **Step 3: Implement `src/yuanmeng_mcp/solvers/mech_assembly.py`**

- Check both `kinematics_stage_status != "valid" or kinematics is None` and `pcb_stage_status != "valid" or pcb is None`; if either fails, return `(MechAssemblyResult(verification_banner=..., errors=[DiagnosticItem(code="UPSTREAM_STAGE_INVALID", ...)]), None)` immediately without importing `build123d`.
- Otherwise run `scene = build_mech_scene(...)`, `interference = run_interference_check(...)`, `mass_com = compute_exact_com(...)`.
- Emit structured diagnostics:
  - `LID_CLEARANCE_INSUFFICIENT` (error) when `dims.lid_clearance_mm < 1.5 - 1e-6`, reporting actual clearance, required `auto_height_mm`, and suggesting raising `target_body_height_mm` or switching `header_orientation="right_angle"` and re-running `circuit_compose → pcb_form_solve → mech_assembly_build`.
  - `INTERFERENCE_DETECTED` (error) when `interference.stats.has_collisions` is True, summarizing static, pose, and transition collision counts and first offending pair/frame, with actionable suggestions (raise `target_body_height_mm` / switch `"right_angle"` for lid collisions; adjust pose angles / hip spacing for leg collisions).
  - `COM_OUTSIDE_SUPPORT` (error) if `not mass_com.com_in_stand_support`.
- Note: even when `errors` is non-empty (e.g. `INTERFERENCE_DETECTED`), return `(result, scene)` so Task 6 can still export diagnostic meshes & `interference_report.json` (so the M4 viewer can highlight the colliding parts in red!) while saving the `mech_assembly` stage status as `"failed"`!

- [ ] **Step 4: Run tests to verify they pass**

Run: `uv run --no-sync pytest tests/test_mech_assembly_solver.py -v`
Expected: All 4 tests PASS.

- [ ] **Step 5: Commit**

```bash
git add src/yuanmeng_mcp/solvers/mech_assembly.py tests/test_mech_assembly_solver.py
git commit -m "feat(m3): mechanical assembly orchestrator with upstream guards and diagnostics"
```

---

### Task 6: Wire `mech_assembly_build` MCP Tool, Atomic Export Swap, Workflow Guide, README & Live Windows `stdio` E2E

**Files:**
- Modify: `src/yuanmeng_mcp/server.py`
- Modify: `src/yuanmeng_mcp/workflow/workflow_guide.md`
- Modify: `README.md`
- Modify: `tests/test_mcp_server_e2e.py`

**Interfaces:**
- Consumes: `solve_mech_assembly`, `MechAssemblyResult` (`solvers/mech_assembly.py`), `export_mech_artifacts` (`exporters/mech_export.py`), `MechAssemblyInput` (`solvers/mech_geometry.py`).
- Produces:
  - `YuanmengService.mech_assembly_build(project_id, wall_thickness_mm=2.0, clearance_mm=0.30, target_body_height_mm=None, wire_slot_width_mm=10.0, wire_slot_height_mm=5.0, transition_step_deg=8.0) -> dict[str, Any]`
  - Registered async MCP tool `mech_assembly_build` (via `anyio.to_thread.run_sync`, serialized with `self._lock`), bringing MCP server tool count to 6 (`catalog_query`, `kinematics_and_power_solve`, `circuit_compose`, `pcb_form_solve`, `mech_assembly_build`, `project_status`).
  - Atomic directory swap helper `_write_mech_artifacts(...)` that stages the entire `artifacts/mech/` tree into a sibling temp dir, verifies required files + `validate_urdf`, swaps the directory atomically (backing up and restoring any previous `artifacts/mech/` on failure), and converts any export exception into `EXPORT_FAILED` while saving `mech_assembly` as `failed`.

- [ ] **Step 1: Write failing E2E & live `stdio` tests in `tests/test_mcp_server_e2e.py`**

Add tests to `tests/test_mcp_server_e2e.py`:
1. `test_m1_m2_m3_e2e_linkage_height_repair_and_staleness(tmp_path)`:
   - Full pipeline: `kinematics_and_power_solve` → `circuit_compose` → `pcb_form_solve` → `mech_assembly_build` → `status == "valid"`, `revision == 1`, all artifacts (`robot.urdf`, `assembly_manifest.json`, `interference_report.json`, `meshes/`, `step/`) exist, `validate_urdf` passes, `verification_banner` contains `vendor_ref_pending_ee_review`, elapsed time `< 30.0 s`.
   - **Hard height cap failure + 90° header recovery (spec §9.2)**:
     - Call `mech_assembly_build(project_id=pid, target_body_height_mm=35.0)` → `status == "failed"`, `INTERFERENCE_DETECTED` and `LID_CLEARANCE_INSUFFICIENT` in `errors`, `interference_report.json` still written with `static_collisions` non-empty (so viewer can show red highlight!).
     - Re-run `circuit_compose` with `header_orientation="right_angle"` → verify `pcb_form` and `mech_assembly` become `stale` via `project_status`.
     - Verify `mech_assembly_build` while `pcb_form` is `stale` returns `UPSTREAM_STAGE_INVALID` without bumping `mech_assembly` revision!
     - Re-run `pcb_form_solve` → `mech_assembly_build(project_id=pid, target_body_height_mm=35.0)` → `status == "valid"`, `errors == []`, `has_collisions is False`!
   - **USB-C slot linkage (spec §9.1)**:
     - Move `usb_c` to `rear_right` (swapping `battery_conn` to `rear_center`) in `pcb_form_solve` → verify `mech_assembly` goes `stale` → re-run `mech_assembly_build` → confirm `port_cutouts` Y-coordinate for `J_USBC` updated to match new PCB placement!
2. `test_mech_assembly_invalid_input_and_export_failure_rollback(tmp_path, monkeypatch)`:
   - Invalid input (`wall_thickness_mm=1.0`, `project_id="../bad"`) returns `INVALID_INPUT` / `INVALID_PROJECT_ID` without touching a previously valid `mech_assembly` stage.
   - After a valid M3 run, monkeypatch `export_mech_artifacts` to raise `RuntimeError("disk full")`: call `mech_assembly_build` → `status == "failed"`, `EXPORT_FAILED` error, and the previous `robot.urdf` + `assembly_manifest.json` on disk remain intact!
3. Update the existing live Windows `stdio` subprocess test (`test_live_stdio_mcp_server_roundtrip`) — or add a dedicated `test_live_stdio_m3_mech_assembly_build` — to invoke `mech_assembly_build` over real `stdio` (without `PYTHONUTF8=1`), asserting:
   - Strictly valid JSON-RPC messages on `stdout` (zero OpenCascade/build123d leakage);
   - `status == "valid"`, `robot.urdf` exists and validates, and wall-clock call duration `<= 30.0 s`.

- [ ] **Step 2: Run new tests to verify they fail**

Run: `uv run --no-sync pytest tests/test_mcp_server_e2e.py -k "m3 or mech_assembly" -v`
Expected: FAIL (`AttributeError: 'YuanmengService' object has no attribute 'mech_assembly_build'`).

- [ ] **Step 3: Implement `mech_assembly_build` in `server.py`, update `workflow_guide.md` and `README.md`**

1. In `src/yuanmeng_mcp/server.py`:
   - Add `_mech_assembly_response` and `_mech_assembly_error_response` helpers returning consistent keys (`project_id`, `status`, `revision`, `staled_downstream`, `body_dims_mm`, `lid_clearance_mm`, `wire_slot_count`, `port_cutouts`, `interference_summary`, `total_mass_g`, `com_xyz_mm`, `com_in_stand_support`, `artifact_paths`, `verification_banner`, `kicad_pcb_disclaimer`, `errors`, `warnings`).
   - Add `_write_mech_artifacts(robot_name, scene, kinematics, interference, com, artifacts_root, dest_dir)`: stages into a sibling temp dir `artifacts_root/.mech_staging_*`, calls `export_mech_artifacts(...)`, backs up existing `dest_dir` via `os.replace` / `shutil.move`, swaps staged dir into `dest_dir`, and restores backup on any failure.
   - Add `YuanmengService.mech_assembly_build(...)` guarded by `with self._lock:`, computing `digest` over `{"input": inp, "kinematics_digest": kin_env.input_digest, "pcb_digest": pcb_env.input_digest}`. When `UPSTREAM_STAGE_INVALID` fires (`scene is None`), return early without writing artifacts or bumping `mech_assembly`. Whenever `scene is not None` (including when `INTERFERENCE_DETECTED` or `LID_CLEARANCE_INSUFFICIENT` fired), still export `artifacts/mech/` atomically via `_write_mech_artifacts` so M4 can highlight colliding parts in red, then call `save_stage("mech_assembly", ...)` (marking `"failed"` if any error diagnostic is present, and marking `preview_export` stale if populated). On any export exception, roll back to prior `artifacts/mech/`, append `EXPORT_FAILED`, and save `"failed"`.
   - Register async MCP tool `@mcp.tool(name="mech_assembly_build", ...)` using `await anyio.to_thread.run_sync(...)` (do NOT import `build123d` at module top level!).
2. In `src/yuanmeng_mcp/workflow/workflow_guide.md`:
   - Update short instructions & stage call order to include step 5 `mech_assembly_build` (`catalog_query → kinematics_and_power_solve → circuit_compose → pcb_form_solve → mech_assembly_build`), and add self-repair rules for `LID_CLEARANCE_INSUFFICIENT`, `INTERFERENCE_DETECTED`, and `COM_OUTSIDE_SUPPORT`.
3. In `README.md`:
   - Document M3 `mech_assembly_build`, generated `artifacts/mech/` tree (`robot.urdf`, `assembly_manifest.json`, `interference_report.json`, `meshes/`, `step/`), two-stage interference checking (`<= 30 s`), and `vendor_ref_pending_ee_review` disclosure.

- [ ] **Step 4: Run full test suite & wheel hygiene check**

Run:
```powershell
uv run --no-sync pytest -v
uv build --wheel
```
Verify:
- Every test in the entire repository PASSES (0 failures, 0 errors, including live Windows `stdio` M1+M2+M3 roundtrip and dev-only Node `elkjs` layout CI).
- Built wheel contains `src/yuanmeng_mcp` modules and catalog data, zero AGPL deps, zero `tests/elk_ci` or ignored docs; remove `dist/` after inspection.

- [ ] **Step 5: Commit**

```bash
git add src/yuanmeng_mcp/server.py src/yuanmeng_mcp/workflow/workflow_guide.md README.md tests/test_mcp_server_e2e.py
git commit -m "feat(m3): expose mech_assembly_build MCP tool with atomic exports, URDF, and live stdio E2E"
```
