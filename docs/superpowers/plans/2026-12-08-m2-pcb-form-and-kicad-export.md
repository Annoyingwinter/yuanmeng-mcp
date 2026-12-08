# M2 PCB Form Factor & KiCad Export Implementation Plan (rev 2)

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

> **Rev 2 (2026-12-08, Claude):** applies the review in `.superpowers/reviews/2026-12-08-m2-plan-review_Claude.md`, approved by the owner. Changes from rev 1: footprints are vendored verbatim from KiCad 8.0.9 (no hand-authored pad coordinates); four M1 catalog footprint/pin errors are corrected; stdout isolation relies on the MCP SDK's fd-level claim (`mcp>=2.3`) instead of `redirect_stdout`; the solver is split into Tasks 2 and 3; shared test fixtures move to `tests/conftest.py`; the default board is 2-layer; a manual EasyEDA Pro import check gates the merge.

**Goal:** Build and verify Milestone M2 of `yuanmeng_mcp`: the `pcb_form_solve` tool, which places the M1 circuit on a board inside M1's `pcb_cavity_max_mm`, checks courtyards, 3D plug keepouts, 4 mm power corridors and PCA9685 orientation, and exports `board.kicad_pcb` (pure Python) plus `pcb_assembly.step` / `pcb_assembly.glb` (`build123d`).

**Architecture:** Footprint geometry is read at runtime from vendored, hash-pinned KiCad 8.0.9 `.kicad_mod` files through a small shared S-expression parser. A deterministic two-phase solver (edge parts and keepouts first, then the interior) produces a `PcbFormResult` in a right-handed board frame. Two exporters consume that result: one writes KiCad 8 board text by embedding the vendored footprint bodies, the other builds `build123d` geometry. `YuanmengService.pcb_form_solve` wires everything into the `pcb_form` stage of the M1 store.

**Tech Stack:** Python 3.11+ (dev venv 3.14, Windows 11), `pydantic>=2.9`, `mcp>=2.3`, `build123d>=0.14.0` (pulls `cadquery-ocp-novtk`; no KiCad, no Java), `pytest>=8.0`.

**Spec:** `docs/superpowers/specs/2026-12-06-ai-hardware-platform-prototype-design.md` (§3.2, §4.2, §5.3, §6.4, §7.1, §8, §9). Predecessor: `docs/superpowers/plans/2026-12-06-m1-core-circuit-loop.md` (merged).

---

## Global Constraints

- Windows 11 first, macOS/Linux compatible; Python `>= 3.11`; `uv`/`uvx`. Zero KiCad, zero Java, zero AGPL (`easyeda2kicad` forbidden).
- **stdout:** MCP JSON-RPC owns the wire. Rely on `mcp>=2.3`'s `stdio_server`, which diverts fd 1 to stderr while serving (C/C++ writes included, Windows std handle rebound). Never import `build123d`/`OCP` at module import time of `server.py`; import lazily inside the exporter. Do not add `redirect_stdout` hacks. The live stdio subprocess test in Task 6 is the gate.
- **Encoding:** explicit `encoding="utf-8"` on every text read/write.
- **Footprints:** only the vendored files under `src/yuanmeng_mcp/catalog/data/kicad_footprints/` (KiCad library tag `8.0.9`, source `https://gitlab.com/kicad/libraries/kicad-footprints`), each SHA-256-pinned in `MANIFEST.json`. The license file is the tag's `LICENSE.md`, copied verbatim. Never bundle `kicad-packages3D` or LCSC assets. Never hand-author pad coordinates.
- **Board frame (all solver and 3D code):** right-handed and consistent with URDF. `X` runs along the board length `0..L` with rear at `X=0` and front at `X=L`. `Y` runs along the width `0..W` with right at `Y=0` and left at `Y=W`. `Z` points up; the board's bottom face is at `Z=0` and its top face at `Z=board_thickness_mm`. Rotation is in degrees, counter-clockwise viewed from `+Z`.
- **KiCad mapping:** `kicad_x = 100.0 + x_mm` and `kicad_y = 100.0 + (W - y_mm)`. Footprint rotation passes through unchanged. Footprint-local coordinates in `.kicad_mod` are KiCad y-down, so convert a local point to the board frame as `(px, -py)` before rotating. In board files, pad and text `(at x y angle)` use footprint-relative x/y, but the angle is absolute (local pad angle plus footprint rotation).
- **Cavity bound:** `kinematics_power.body_envelope.pcb_cavity_max_mm` (length, width) is the hard upper bound. Defaults: thickness `1.6`, corner radius `3.0`, 4 corner holes for M2.5 screws (`drill 2.7`, keepout radius `2.8`, hole centre inset `4.0` from each edge).
- **ESP32 antenna:** keep the antenna end at the `esp32_antenna` edge, with a 2D copper/component keepout `15.0 × 6.0 mm` from the `mcu_esp32s3_wroom_core` parameters (flagged for checking against the Espressif hardware design guidelines).
- **Mating keepouts:** taken from `ComponentSpec.mating_keepout_mm`. A `+Z` box spans from the top face to `top + plug_box_mm[2]`. An `edge_outward` box extends `mating_travel_mm` beyond the board edge the part faces.
- **Corridor:** at least `4.0 mm` clear from each servo buck output bulk cap (`C_OUT_SOLID_L`/`R`) to its header bank (`J_SRV_L0..L3` / `J_SRV_R0..R3`).
- **Disclosure:** every `pcb_form_solve` response carries the `vendor_ref_pending_ee_review` banner and `kicad_pcb_disclaimer`, the latter stating that v1 exports `.kicad_pcb` without `.kicad_sch`, so EasyEDA Pro and KiCad get no schematic back-annotation.
- **Default layers:** `target_layers = 2`. Density warning `PCB_DENSITY_HIGH` when board area / total courtyard area `< 2.0` (2-layer) or `< 1.5` (4-layer); for a 2-layer board the suggestion recommends 4 layers.

## Review Focus

1. **Stale/failed upstream (Task 3 / Task 6):** `pcb_form_solve` with `circuit` empty, failed or stale returns `UPSTREAM_STAGE_INVALID` naming the stage, and never lays out an old netlist.
2. **Edge conflict and cavity rejection (Task 2):** `usb_c="left"` → `EDGE_CONFLICT`; length above the cavity → `BOARD_EXCEEDS_CAVITY`; non-positive or NaN → `INVALID_INPUT`, with an existing valid `pcb_form` left untouched (Task 6).
3. **Pad/net parity (Tasks 1 and 4):** every pin in the expanded circuit binds every pad with that number in `board.kicad_pcb` (ESP32 pad `41` = 1 SMD pad plus 12 via pads; USB-C `S1` = 4 shell pads; TPS56628 pad `9` = 4 entries). No unmapped named pad, no dropped net.
4. **Right-angle headers (Tasks 2 and 5):** `header_orientation="right_angle"` drops the servo keepout top from `>= 15.0 + 1.6` to `<= 5.5 mm`, pushes the keepout out past the side edge, and lowers the 3D `max_z_mm`.
5. **Native stdout writes (Task 6):** a live `tools/call pcb_form_solve` over stdio on Windows, without `PYTHONUTF8=1`, leaves only JSON-RPC lines on stdout and creates all four artifacts.

---

## File Structure

```text
pyproject.toml                                        # Modify (T5/T6): build123d>=0.14.0; mcp>=2.3
README.md                                             # Modify (T5): M2 artifacts, first-run OCP download note
src/yuanmeng_mcp/
├── kicad/__init__.py                                 # Create (T1)
├── kicad/sexpr.py                                    # Create (T1): tokenizer/parser/serializer shared by T1 and T4
├── kicad/footprint.py                                # Create (T1): parse .kicad_mod -> FootprintGeometry
├── catalog/loader.py                                 # Modify (T1): get_footprint, list_components, integrity checks
├── catalog/data/components.json                      # Modify (T1): 4 corrections + courtyards from files
├── catalog/data/blocks/mcu_esp32s3_wroom_core.json   # Modify (T1): USB-C pin names
├── catalog/data/kicad_footprints/MANIFEST.json       # Create (T1)
├── catalog/data/kicad_footprints/<Lib>.pretty/*.kicad_mod   # Create (T1): 21 verbatim files
├── catalog/data/LICENSES/KICAD_LIBRARIES_LICENSE.md  # Create (T1): verbatim LICENSE.md @ 8.0.9
├── models/catalog.py                                 # Modify (T1): PadGeometry, FootprintGeometry
├── solvers/pcb_form.py                               # Create (T2, extended T3)
├── exporters/__init__.py                             # Create (T4)
├── exporters/kicad_pcb.py                            # Create (T4)
├── exporters/pcb_3d.py                               # Create (T5)
├── workflow/workflow_guide.md                        # Modify (T6)
└── server.py                                         # Modify (T6)
tests/
├── conftest.py                                       # Create (T1): shared fixtures
├── test_footprint_catalog.py                         # Create (T1)
├── test_pcb_form_solver.py                           # Create (T2, extended T3)
├── test_kicad_pcb_exporter.py                        # Create (T4)
├── test_pcb_3d_exporter.py                           # Create (T5)
└── test_mcp_server_e2e.py                            # Modify (T6)
```

Vendored source files (already downloaded and inspected by the plan author; copy them verbatim from the scratch download or re-fetch from the URL pattern `https://gitlab.com/kicad/libraries/kicad-footprints/-/raw/8.0.9/<Lib>.pretty/<Name>.kicad_mod`):

| Lib:Name | Distinct named pads |
|---|---|
| `RF_Module:ESP32-S3-WROOM-1` | `1..41` (`41` = 1 SMD + 12 thru-hole via pads; 9 unnamed paste pads) |
| `Package_SO:TSSOP-28_4.4x9.7mm_P0.65mm` | `1..28` |
| `Package_SO:TI_SO-PowerPAD-8` | `1..9` (`9` ×4) |
| `Package_TO_SOT_SMD:SOT-23-6` | `1..6` |
| `Package_SO:SOIC-8_3.9x4.9mm_P1.27mm` | `1..8` |
| `Resistor_SMD:R_0603_1608Metric`, `Capacitor_SMD:C_0603_1608Metric`, `Capacitor_SMD:C_0805_2012Metric`, `Capacitor_SMD:CP_Elec_6.3x5.9`, `Inductor_SMD:L_7.3x7.3_H4.5`, `Inductor_SMD:L_Bourns-SRN4018`, `Diode_SMD:D_SMA`, `LED_SMD:LED_0603_1608Metric`, `Fuse:Fuse_2920_7451Metric`, `Button_Switch_SMD:SW_SPST_B3U-1000P`, `Connector_JST:JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical` | `1,2` |
| `Connector_AMASS:AMASS_XT30PW-M_1x02_P2.50mm_Horizontal` | `1,2` (+2 unnamed mechanical) |
| `Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical` / `_Horizontal` | `1,2,3` |
| `Button_Switch_SMD:SW_SPDT_CK_JS102011SAQN` | `1,2,3` (+2 NPTH) |
| `Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12` | `A1 A4 A5 A6 A7 A8 A9 A12 B1 B4 B5 B6 B7 B8 B9 B12 S1` (`S1` ×4; +2 NPTH) |

---

### Task 1: Vendored KiCad Footprints, S-expression Parser, and Catalog Corrections

**Files:** Create `kicad/__init__.py`, `kicad/sexpr.py`, `kicad/footprint.py`, `catalog/data/kicad_footprints/**`, `catalog/data/LICENSES/KICAD_LIBRARIES_LICENSE.md`, `tests/conftest.py`, `tests/test_footprint_catalog.py`. Modify `models/catalog.py`, `catalog/loader.py`, `catalog/data/components.json`, `catalog/data/blocks/mcu_esp32s3_wroom_core.json`, `tests/test_catalog_integrity.py` (only where it pins the corrected values).

**Catalog corrections (each confirmed against the 8.0.9 listing and the part number):**
1. `ti_tps56628dda`: the `DDA` suffix means the SO PowerPAD-8 package, so set `package="SO-8-PowerPAD"` and `kicad_footprint_ref="Package_SO:TI_SO-PowerPAD-8"` (`HTSSOP-8-1EP_*` does not exist at 8.0.9 and is the wrong package).
2. `conn_xt30pw_m`: `kicad_footprint_ref="Connector_AMASS:AMASS_XT30PW-M_1x02_P2.50mm_Horizontal"`.
3. `ind_3u3_3a_smd`: `kicad_footprint_ref="Inductor_SMD:L_Bourns-SRN4018"`.
4. `conn_usbc_16p`: replace the 16 pins with the 17 official pad names. GND is `A1 A12 B1 B12`, VBUS is `A4 A9 B4 B9`, then `A5`/`B5` CC1/CC2, `A6`/`B6` D+, `A7`/`B7` D−, `A8`/`B8` SBU1/SBU2, and `S1` SHIELD (GND domain). Keep the existing pin names/types for the signals, and set `footprint_pad_count=17`. In `mcu_esp32s3_wroom_core.json` rewrite the references: the VBUS net becomes `J_USBC.A4 A9 B4 B9`, the GND net becomes `J_USBC.A1 A12 B1 B12 S1`, and the `VBUS_USB` port `pin_ref` becomes `J_USBC.A4`. SBU pins stay as M1 had them (check how M1 terminates them and keep that behaviour).
5. Every component: set `courtyard_mm[0:2]` to the parsed `F.CrtYd` bbox size (width along local x, height along local y), rounded to 0.01. Keep `courtyard_mm[2]` (component height).

**Interfaces — Produces:**
- `kicad/sexpr.py`: `SExpr = str | list["SExpr"]`, plus `parse_sexpr(text: str) -> SExpr` (quoted strings with `\"` escapes, raises `ValueError` on unbalanced parens or trailing tokens) and `dump_sexpr(node: SExpr, indent: int = 0) -> str` (quotes atoms that need it; one child list per line). Atoms keep their quotes stripped, and quoted atoms are a `QuotedStr(str)` subclass, so that `dump_sexpr` round-trips them quoted.
- `models/catalog.py`:
  - `PadGeometry`: `number: str` (`""` for unnamed), `pad_type: Literal["smd","thru_hole","np_thru_hole","connect"]`, `shape: str`, `at_mm: tuple[float,float]`, `angle_deg: float`, `size_mm: tuple[float,float]`, `drill_mm: float | None`, `layers: list[str]`.
  - `FootprintGeometry`: `ref: str` (`"Lib:Name"`), `courtyard_bbox_mm: tuple[float,float,float,float]` (`xmin, ymin, xmax, ymax` in local KiCad y-down coordinates, from `F.CrtYd` lines/rects/arcs/polys), `pads: list[PadGeometry]`, `named_pad_numbers: frozenset[str]` (distinct non-empty numbers excluding `np_thru_hole`), `sha256: str`, `source_text: str`.
- `kicad/footprint.py`: `parse_footprint(ref: str, text: str) -> FootprintGeometry`.
- `catalog/loader.py`: `CatalogRepository.get_footprint(ref: str) -> FootprintGeometry` (lazily cached; raises `KeyError` for an unknown ref), `CatalogRepository.list_components() -> list[ComponentSpec]`. `validate_integrity()` gains checks, each reported as a string naming the component:
  - the ref is listed in the manifest;
  - the file hash equals the manifest;
  - `named_pad_numbers == {p.pin_num for p in pins}`;
  - `len(named_pad_numbers) == footprint_pad_count`;
  - catalog courtyard x/y within `0.05` of the parsed bbox size.
- `MANIFEST.json`: `{"kicad_library_tag": "8.0.9", "source": "<gitlab url>", "license_file": "LICENSES/KICAD_LIBRARIES_LICENSE.md", "footprints": {"<Lib:Name>": {"path": "<Lib>.pretty/<Name>.kicad_mod", "sha256": "<hex>"}}}`.
- `tests/conftest.py` fixtures (session scope where pure):
  - `catalog`;
  - `kin` (the M1 demo: `RobotSpecInput(name="pet", target_length_mm=120, target_width_mm=80)`, `mg90s`, `lipo_2s_800mah_20c_xt30`, hip spacing `84 × 64`, thigh `45`, shin `48`);
  - `circ_vert` and `circ_ra` (`ExpandedCircuit` from `compose_circuit` on `MANDATORY_BLOCKS` with vertical and `right_angle` headers, each asserted error-free);
  - `MANDATORY_BLOCKS` constant importable from `tests/conftest.py`.

- [ ] **Step 1: Write failing tests** in `tests/test_footprint_catalog.py`:
  - `test_parse_sexpr_roundtrip_and_errors`: `parse_sexpr('(a "b c" (d 1.5))')` equals `["a", "b c", ["d", "1.5"]]`; `dump_sexpr` → `parse_sexpr` round-trips; `parse_sexpr("(a (b)")` and `parse_sexpr("(a) b")` raise `ValueError`.
  - `test_manifest_hashes_match_vendored_files`: 21 entries; every file exists and its SHA-256 matches.
  - `test_every_component_pin_set_equals_official_named_pads`: `repo.validate_integrity() == []`; for every component `get_footprint(ref).named_pad_numbers == {p.pin_num ...}`.
  - `test_multi_pad_pins_are_preserved`: ESP32 has 13 pads numbered `"41"`; USB-C has 4 pads `"S1"` and `named_pad_numbers` has 17 entries; TI_SO-PowerPAD-8 has 4 pads `"9"`.
  - `test_corrected_catalog_refs`: the three refs in corrections 1–3 equal the new values.
  - `test_license_file_is_verbatim_kicad_license`: the packaged license file contains `"CC-BY-SA 4.0"` and `"KiCad"`, and the manifest's `license_file` points to it.
- [ ] **Step 2:** `uv run pytest tests/test_footprint_catalog.py -v` → FAIL (missing module).
- [ ] **Step 3:** Copy the 21 files and the license verbatim (no edits, LF/CRLF untouched, binary copy). Write the manifest (hashes computed over the bytes). Implement the parser, the footprint parser and the loader additions. Apply corrections 1–5. Add `tests/conftest.py` and switch the existing tests' local `catalog`/`MANDATORY_BLOCKS` definitions to the shared fixtures only where that removes duplication without changing assertions.
- [ ] **Step 4:** `uv run pytest -v` → all PASS (M1 tests included; the USB-C pin change must keep ERC clean).
- [ ] **Step 5:** Commit `feat(m2): vendor pinned KiCad 8.0.9 footprints, add s-expr parser, correct catalog footprint refs and USB-C pads`.

---

### Task 2: PCB Form Solver — Frame, Guards, Edge Parts, Holes, Mating Keepouts

**Files:** Create `solvers/pcb_form.py`, `tests/test_pcb_form_solver.py`.

**Interfaces — Consumes:** `KinematicsPowerResult`, `ExpandedCircuit`, `CatalogRepository.get_component/get_footprint`, `DiagnosticItem`.

**Produces** (all `BaseModel`, in `solvers/pcb_form.py`):
- `EdgeSlot = Literal["front","front_left","front_center","front_right","rear","rear_left","rear_center","rear_right","left","right"]`. Bare `"front"`/`"rear"` mean `*_center`.
- `PcbFormInput`:
  - `board_length_mm: float | None` and `board_width_mm: float | None` (each `Field(default=None, gt=0, allow_inf_nan=False)`; `None` = use the cavity maximum);
  - `board_thickness_mm=1.6`, `corner_radius_mm=3.0` (`ge=0`), `mounting_hole_dia_mm=2.7`, `target_layers: Literal[2,4]=2`;
  - `edge_assignments: dict[str, EdgeSlot]`, merged over the defaults `{"usb_c":"rear_center","power_switch":"rear_left","battery_conn":"rear_right","servo_headers_left":"left","servo_headers_right":"right","esp32_antenna":"front"}`. An unknown key → `INVALID_INPUT`.
- `MountingHole(id, x_mm, y_mm, drill_mm, keepout_radius_mm)`.
- `PlacedComponent`:
  - `refdes`, `local_ref`, `block_id`, `component_id`, `kicad_footprint_ref`, `value`, `procurement_ref`;
  - `x_mm`, `y_mm` (footprint origin), `rotation_deg`, `side: Literal["top"]="top"`;
  - `courtyard_board_mm: tuple[float,float,float,float]` (board-frame AABB after rotation), `height_mm: float`, `zone: str`.
- `MatingKeepoutBox(refdes, label, min_xyz_mm, max_xyz_mm, direction: Literal["+Z","edge_outward"])`.
- `KeepoutZone2D(name, x_min_mm, y_min_mm, x_max_mm, y_max_mm, reason)`.
- `PowerCorridorReport(rail_net, min_width_mm, passed, corridor_rect_mm)`.
- `PcbFormResult`:
  - board: `board_length_mm`, `board_width_mm`, `board_thickness_mm`, `corner_radius_mm`, `target_layers`, `cavity_max_mm`;
  - layout: `mounting_holes`, `placements`, `antenna_keepout: KeepoutZone2D | None`, `mating_keepouts`, `power_corridors` (empty until Task 3);
  - checks: `pca9685_rotation_deg: float = 0.0`, `ratsnest_crossings: int = 0`, `courtyard_area_ratio: float = 0.0`;
  - disclosure: `kicad_pcb_disclaimer`, `verification_banner` (copied from the circuit stage's banner text, built with M1's `_build_verification_banner` equivalent from `circuit.verification_statuses`);
  - `errors`, `warnings`.
- `solve_pcb_form(inp: PcbFormInput, kinematics: KinematicsPowerResult | None, circuit: ExpandedCircuit | None, catalog: CatalogRepository, circuit_stage_status: str = "valid") -> PcbFormResult`. Never raises for user input. On any error it returns a result with an empty `placements` list.
- Helper `footprint_board_aabb(fp: FootprintGeometry, x_mm: float, y_mm: float, rotation_deg: float) -> tuple[float,float,float,float]`, which rotates the four courtyard corners using the global frame rule (`(px,-py)` then CCW).

**Behaviour in this task:**
- **Guards, in this order:**
  1. `kinematics` or `circuit` is `None`, or `circuit_stage_status != "valid"` → `UPSTREAM_STAGE_INVALID` (`field` names the stage: `kinematics_power` or `circuit`).
  2. Size above the cavity → `BOARD_EXCEEDS_CAVITY`.
  3. Two edge-exclusive groups resolve to the same slot, or a rear/front part is sent to `left`/`right` while a servo bank is there → `EDGE_CONFLICT`, with a suggestion listing the free slots.
- **Edge-part recognition** by `local_ref` in the circuit: `J_USBC` (usb_c), `SW_PWR` (power_switch), the battery connector component in `power_input_2s_usb_iso` (battery_conn: `conn_xt30pw_m` or `conn_ph20_2p`), `J_SRV_L0..3` (left bank), `J_SRV_R0..3` (right bank), and the ESP32 module. Check the actual local refs in the block JSON files and use those; record them as module constants.
- **Placement:**
  - holes at the 4 corners;
  - rear parts flush at `X≈0` in their slot thirds (left third = high Y);
  - each servo bank spread along X in the middle 60% of its side edge, pin row parallel to the edge, `+Z` headers inset so the courtyard touches the edge, right-angle headers rotated so the plug opens outward;
  - the ESP32 at the antenna edge with the antenna end flush and the 15 × 6 keepout zone beyond the module body inside the board.
  - Choose rotations from {0, 90, 180, 270} so that `edge_outward` parts face their edge.
- **Mating keepouts** for every placed part with `mating_keepout_mm`, following the Global Constraints rule; `label` = refdes.

- [ ] **Step 1: Write failing tests** (fixtures from `conftest.py`):
  - `test_missing_or_stale_upstream_returns_upstream_stage_invalid`: `solve_pcb_form(PcbFormInput(), None, None, catalog)` and `solve_pcb_form(PcbFormInput(), kin, circ_vert, catalog, circuit_stage_status="stale")` both contain `UPSTREAM_STAGE_INVALID` and no placements.
  - `test_edge_conflict_and_oversize_rejected`: `edge_assignments={"usb_c":"left"}` → `EDGE_CONFLICT`; `board_length_mm=cavity[0]+10` → `BOARD_EXCEEDS_CAVITY`; `PcbFormInput(board_width_mm=float("nan"))` raises `ValidationError`.
  - `test_edge_parts_holes_and_vertical_keepouts`: no errors; 4 holes, each centre `4.0` from two edges; USB-C AABB touches `X<=0.5`; all 4 `J_SRV_L*` AABBs touch `Y>=W-0.5` and all `J_SRV_R*` touch `Y<=0.5`; 8 `J_SRV` keepouts with `max_z >= 1.6 + 15.0`; the antenna keepout lies inside the board and touches `X=L`.
  - `test_right_angle_headers_drop_z_and_extend_outward` (with `circ_ra`): no errors; all 8 servo keepouts `max_z <= 5.5`; every left one has `max_y > W`, every right one has `min_y < 0`.
  - `test_footprint_board_aabb_rotation_convention`: a footprint whose courtyard bbox is local `(-1,-2,3,4)`, placed at `(10,20)` with rotation 0, maps to `(9,16,13,22)`; with 90° it maps to `(8,19,14,23)`.
- [ ] **Step 2:** run → FAIL (module missing).
- [ ] **Step 3:** implement.
- [ ] **Step 4:** `uv run pytest tests/test_pcb_form_solver.py -v` → PASS.
- [ ] **Step 5:** Commit `feat(m2): pcb form solver frame, upstream/cavity/edge guards, edge placement and mating keepouts`.

---

### Task 3: PCB Form Solver — Interior Packing, Overlap Checks, Corridors, PCA9685 Orientation, Density

**Files:** Modify `solvers/pcb_form.py`, `tests/test_pcb_form_solver.py`.

**Behaviour:**
- **Interior placement order:**
  1. left servo buck block parts inboard of the left bank, and right likewise;
  2. `C_OUT_SOLID_L`/`R` nearest their bank;
  3. the PCA9685 centred between the banks;
  4. the remaining parts packed by block into shelf rows in free space, inside keepouts and the hole keepout circles (treated as squares).
- If the board was not given explicitly and packing fails, grow the board toward the cavity maximum in 2 mm steps. If it still fails, report `PCB_PACKING_FAILED` (error) naming the unplaced refdes.
- **`COURTYARD_OVERLAP`** (error): any pair of placement AABBs, or an AABB against a hole keepout square or the antenna zone, intersecting by more than `0.01 mm`. Also check that no AABB leaves the board outline (`OUT_OF_BOARD`), except `edge_outward` parts, which may overhang their own edge by at most their courtyard depth beyond the body.
- **Corridors:** for each side, the axis-aligned rectangle spanning the bulk cap centre to the far end of its bank, measured across the clear width perpendicular to the current flow, excluding parts belonging to the same rail net path (the bank, the bulk cap, the buck output inductor). `passed = min_width_mm >= 4.0`; on failure raise `POWER_CORRIDOR_BLOCKED` (error).
- **PCA9685 rotation:** try 0/90/180/270 and count segment crossings between straight lines from each `LEDn` output pin pad to its servo header signal pin. Keep the minimum; on ties keep the lowest angle. Store `pca9685_rotation_deg` and `ratsnest_crossings`. Recompute placements of its block parts after rotating.
- **Density:** `courtyard_area_ratio = board area / sum of courtyard AABB areas`; warn `PCB_DENSITY_HIGH` per Global Constraints.

- [ ] **Step 1: Add failing tests:**
  - `test_default_layout_places_every_component_without_overlap`: no errors; `{p.refdes} == {c.refdes for c in circ_vert.components}`; pairwise AABB intersection ≤ 0.01; every AABB clears hole squares and the antenna zone; board ≤ cavity.
  - `test_power_corridors_pass_at_4mm`: 2 reports, both `passed` with `min_width_mm >= 4.0`.
  - `test_pca9685_rotation_is_minimum_crossing_and_deterministic`: two solves give identical `model_dump()`; `pca9685_rotation_deg in {0,90,180,270}`.
  - `test_density_warning_on_tiny_board`: a board of 60 × 30 inside the cavity → either a `PCB_PACKING_FAILED` error or a `PCB_DENSITY_HIGH` warning, never an exception.
- [ ] **Step 2:** run → FAIL.  **Step 3:** implement.  **Step 4:** `uv run pytest tests/test_pcb_form_solver.py -v` → PASS.
- [ ] **Step 5:** Commit `feat(m2): interior packing, courtyard/out-of-board checks, 4mm power corridors, PCA9685 orientation and density`.

---

### Task 4: Pure-Python KiCad 8 `.kicad_pcb` Exporter and Structural Validator

**Files:** Create `exporters/__init__.py`, `exporters/kicad_pcb.py`, `tests/test_kicad_pcb_exporter.py`.

**Produces:**
- `export_kicad_pcb(pcb: PcbFormResult, circuit: ExpandedCircuit, catalog: CatalogRepository, output_path: Path) -> Path`: writes UTF-8 and returns the path.
- `validate_kicad_pcb_text(content: str, expected_refdes: set[str], expected_pad_nets: dict[tuple[str,str], str]) -> list[str]`, where the dict key is `(refdes, pad_number)` and the value is the net name.

**Output contract:**
- Root header: `(kicad_pcb (version 20240108) (generator "yuanmeng_mcp") (generator_version "0.2") (general (thickness 1.6) (legacy_teardrops no)) (paper "A4")`.
- Layer table: the standard KiCad 8 table. `(0 "F.Cu" signal)` and `(31 "B.Cu" signal)`, plus `(1 "In1.Cu" signal)` and `(2 "In2.Cu" signal)` when `target_layers == 4`. Include `(44 "Edge.Cuts" user)` and the F/B `SilkS`/`Mask`/`Paste`/`CrtYd`/`Fab` layers.
- `(net 0 "")`, then one `(net i "name")` per circuit net, sorted by name.
- `Edge.Cuts`: a closed outline of 4 `gr_line` plus 4 `gr_arc` at the corners (or 4 `gr_line` when `corner_radius_mm == 0`).
- 4 mounting holes as `(footprint "MountingHole:MountingHole_2.7mm_M2.5"` footprints with one `np_thru_hole circle` pad of `drill = drill_mm`.
- **Component footprints**, one per placement, built from the vendored `source_text`:
  - set `(at kx ky rot)` and `(layer "F.Cu")`;
  - replace the `Reference`/`Value` property values and add `(property "LCSC" "<procurement_ref>")`;
  - drop `fp_text` user items, `version`, `generator` and `generator_version`;
  - keep graphics and `model` verbatim;
  - set each pad's angle to absolute (local + rot) and add `(net i "name")` to every pad whose number is a connected pin (from `circuit.pin_rows`); unnamed pads and NPTH get no net;
  - give every element a deterministic `uuid5(NAMESPACE_URL, "yuanmeng:" + path)`.
- Byte-identical output on repeated calls with the same input.
- **Validator** (reuses `parse_sexpr`): root is `kicad_pcb`; balanced; the Edge.Cuts endpoints form one closed loop (tolerance 0.001); every expected refdes is present exactly once; every `(refdes, pad)` in `expected_pad_nets` binds to exactly that net on every pad with that number; every pad net index is declared.

- [ ] **Step 1: Failing tests:**
  - `test_export_has_full_pad_net_coverage` (uses the Task 3 default `pcb` built from the fixtures): `validate_kicad_pcb_text(text, refdes_set, pad_nets_from_pin_rows) == []`; text contains `(version 20240108)`, `(44 "Edge.Cuts" user)`, `(property "LCSC"`; ESP32 pad `"41"` occurs 13 times, all with the `GND` net.
  - `test_export_is_deterministic`: two exports are byte-equal.
  - `test_kicad_coordinates_flip_y`: for the USB-C placement, the parsed `(at kx ky rot)` equals `(100+x, 100+W-y, rot)` within 1e-6.
  - `test_four_layer_table`: `target_layers=4` → `In1.Cu` and `In2.Cu` are present; the default has neither.
  - `test_validator_catches_errors`: an unbalanced paren, a missing refdes, a wrong pad net and an open outline each produce at least one issue.
- [ ] **Step 2:** FAIL.  **Step 3:** implement.  **Step 4:** PASS.
- [ ] **Step 5:** Commit `feat(m2): pure-Python KiCad 8 .kicad_pcb exporter embedding vendored footprints, with structural validator`.

---

### Task 5: `build123d` PCB 3D Exporter (STEP + GLB)

**Files:** Modify `pyproject.toml` (`build123d>=0.14.0`) and `README.md`. Create `exporters/pcb_3d.py` and `tests/test_pcb_3d_exporter.py`.

**Produces:**
- `Pcb3DExportResult(step_path: str, glb_path: str, overall_bbox_mm: tuple[float,float,float], max_z_mm: float, part_count: int)`.
- `export_pcb_3d(pcb: PcbFormResult, output_dir: Path) -> Pcb3DExportResult`.

**Behaviour:**
- `build123d` is imported inside the function.
- The board is a 1.6 mm box at the corners with fillets of `corner_radius_mm` and 4 holes.
- Each placement becomes a simple labelled box: its board AABB footprint, `height_mm` tall, sitting on the top face. Pin headers become a box plus pin stubs. Right-angle headers become a low box plus horizontal pins pointing toward their edge. The ESP32 becomes a shield box plus a thinner antenna section.
- Mating keepouts are not part of the solid export.
- Export with `export_step` and `export_gltf(..., binary=True)`. If the OCC writers fail on a non-ASCII path, write into `tempfile.TemporaryDirectory()` and `shutil.move` the files.
- `max_z_mm` = top of the tallest body.

- [ ] **Step 1:** add the dependency, `uv sync`, then write failing tests:
  - `test_export_step_and_glb` (into `tmp_path / "圆梦测试"`): the STEP is more than 5000 bytes and starts with `ISO-10303-21;`; the GLB starts with `b"glTF"` and is more than 2000 bytes; `part_count == len(pcb.placements) + 1`.
  - `test_right_angle_lowers_max_z`: `res_ra.max_z_mm < res_vert.max_z_mm`.
- [ ] **Step 2:** FAIL.  **Step 3:** implement, and add the README note on the M2 artifacts and the first-run OCP wheel download (~hundreds of MB).  **Step 4:** PASS.
- [ ] **Step 5:** Commit `feat(m2): build123d PCB assembly STEP/GLB exporter`.

---

### Task 6: MCP Tool `pcb_form_solve`, Workflow Guide, Live E2E

**Files:** Modify `server.py`, `workflow/workflow_guide.md`, `pyproject.toml` (`mcp>=2.3`), `tests/test_mcp_server_e2e.py`.

**Produces:** `YuanmengService.pcb_form_solve(project_id, board_length_mm=None, board_width_mm=None, corner_radius_mm=3.0, mounting_hole_dia_mm=2.7, target_layers=2, edge_assignments=None) -> dict`:
- Validate `project_id` and `PcbFormInput` before touching the store; failures return `INVALID_PROJECT_ID`/`INVALID_INPUT` with `status="failed"` and no stage write.
- Load the `kinematics_power` and `circuit` envelopes, and pass `circuit_stage_status=state.stages["circuit"].status`.
- If the solve has errors, call `save_stage("pcb_form", None-or-result, ...)` as M1 does for failed stages. Exception: an upstream-invalid result does not overwrite an existing valid `pcb_form`; it returns failed without saving.
- On success, write `artifacts/pcb/pcb_layout.json`, `board.kicad_pcb`, `pcb_assembly.step` and `pcb_assembly.glb`.
- Digest = `{"input": inp, "circuit_digest": circuit_env.input_digest}`.
- Return:
  - status: `project_id`, `status`, `revision`, `staled_downstream`;
  - board: `board_mm: [L, W, T]`, `target_layers`, `placement_count`;
  - checks: `mating_keepouts`, `power_corridors`, `pca9685_rotation_deg`, `courtyard_area_ratio`;
  - `artifact_paths`, `kicad_pcb_disclaimer`, `verification_banner`, `errors`, `warnings`.
- The MCP tool is registered as `async def`, and calls the service via `await anyio.to_thread.run_sync(...)` so the CAD export does not block the event loop.
- `workflow_guide.md` order becomes `catalog_query → kinematics_and_power_solve → circuit_compose → pcb_form_solve`. Add repair rules: on `EDGE_CONFLICT` pick a free slot from the suggestion; on a lid-height or keepout concern switch `header_orientation` to `right_angle` and re-run `circuit_compose` → `pcb_form_solve`. Add the `.kicad_pcb` disclaimer. Keep the single-source split that `load_workflow_guide()` expects.

- [ ] **Step 1: Failing tests:**
  - `test_m1_m2_e2e_usb_linkage_conflict_and_stale` (service level, `tmp_path` workspace):
    1. demo kinematics + circuit + `pcb_form_solve` → `valid`, the 4 artifacts exist, the disclaimer is non-empty;
    2. `edge_assignments={"usb_c":"rear_right","battery_conn":"rear_center"}` → `valid`, `revision == 2`, the USB-C placement x/y changed;
    3. `{"usb_c":"left"}` → `EDGE_CONFLICT`, and `project_status` still shows the previous `pcb_form` data (it is saved as failed; check revision 3 and `status == "failed"`);
    4. re-run kinematics with `mg92b` → `project_status` shows `circuit` and `pcb_form` `stale`; `pcb_form_solve` → `UPSTREAM_STAGE_INVALID` and the revision is unchanged.
  - `test_pcb_form_solve_invalid_input_does_not_mutate`: `board_length_mm=-5` → `INVALID_INPUT`, revision unchanged.
  - Extend the live stdio subprocess test (no `PYTHONUTF8`): after the M1 calls, `tools/call pcb_form_solve` with default args; every stdout line parses as JSON-RPC; the result is `valid`; the 4 files exist.
- [ ] **Step 2:** FAIL.  **Step 3:** implement.
- [ ] **Step 4:** `uv run pytest -v` → all PASS. `uv build --wheel`: the wheel contains `kicad_footprints/MANIFEST.json`, the 21 `.kicad_mod` files and `LICENSES/KICAD_LIBRARIES_LICENSE.md`, and excludes `tests/`. Remove `dist/`.
- [ ] **Step 5:** Commit `feat(m2): expose pcb_form_solve MCP tool with KiCad/3D exports and live stdio verification`.

**Merge gate (manual, owner):** import the generated `board.kicad_pcb` into EasyEDA Pro (嘉立创EDA专业版) and confirm the outline, the 4 holes, every placed footprint and the ratsnest appear. Record the result in the SDD ledger before merging.

---

## Self-Review

- **Spec coverage:** §3.2 licensing → T1; §4.2/§6.4 semantic edges, keepouts, corridor, orientation, density → T2/T3; `.kicad_pcb` → T4; STEP/GLB → T5; §7.1 tool and §5.3 staleness → T6; §8.3 import check → merge gate.
- **Types:** `FootprintGeometry` (T1) → T2/T4; `PcbFormResult`, `PlacedComponent.courtyard_board_mm`/`height_mm` (T2) → T3/T4/T5; `export_kicad_pcb`, `export_pcb_3d` → T6.
- **Review Focus:** items 1–5 are pinned in T2/T3/T6, T2/T6, T1/T4, T2/T5 and T6.
