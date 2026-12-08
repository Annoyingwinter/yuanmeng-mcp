# M2 PCB Form Factor & KiCad Export Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build and verify Milestone M2 of `yuanmeng_mcp` — semantic PCB layout solver (`pcb_form_solve`) bounded by M1's upstream `pcb_cavity_max_mm`, curated KiCad-compatible footprint geometry + CC-BY-SA 4.0 attribution, 3D mating-plug keepout volumes, 4 mm high-current power corridor & ratsnest orientation checks, `build123d` PCB 3D STEP/GLB export, and pure-Python KiCad 8+ `.kicad_pcb` export wired into the MCP `stdio` server.

**Architecture:** Extend the existing `ProjectState` (`pcb_form` stage) with a deterministic 2D/3D PCB form solver consuming `KinematicsPowerResult.body_envelope.pcb_cavity_max_mm` and `ExpandedCircuit`; keep KiCad footprint pad geometry in a versioned JSON catalog verified against `components.json`; emit `board.kicad_pcb` via a zero-dependency pure-Python S-expression generator and `pcb_assembly.step`/`pcb_assembly.glb` via `build123d` (with strict `stdout`-to-`stderr` isolation), then expose `pcb_form_solve` through `YuanmengService` and MCP `stdio`.

**Tech Stack:** Python 3.11+ (verified Python 3.14 on Windows 11), `pydantic>=2.9`, `mcp>=1.2`, `build123d>=0.14.0` (pulls native `cadquery-ocp-novtk` wheel on Windows — no local KiCad, no Java), `pytest>=8.0`.

**Spec:** [2026-12-06-ai-hardware-platform-prototype-design.md](file:///E:/圆梦/docs/superpowers/specs/2026-12-06-ai-hardware-platform-prototype-design.md) (§3.2, §4.2, §5.3, §6.4, §7.1, §8, §9)

**Predecessor Plan (Completed on `main`):** [2026-12-06-m1-core-circuit-loop.md](file:///E:/圆梦/docs/superpowers/plans/2026-12-06-m1-core-circuit-loop.md)

---

## Global Constraints

- Runtime: Windows 11 primary target + macOS/Linux; Python `>= 3.11`; `uv` / `uvx`; ZERO local KiCad, ZERO Java, ZERO AGPL-3.0 dependencies (`easyeda2kicad` strictly forbidden).
- `stdio` isolation: MCP JSON-RPC owns `stdout`. Importing or executing `build123d` / `OCP` (C++ OpenCascade bindings) MUST NEVER emit stray text to `stdout`; wrap CAD import/export with explicit stdout protection and verify in a live MCP `stdio` subprocess test.
- Encoding: Explicit `encoding="utf-8"` on EVERY file read/write (`.kicad_pcb`, `pcb_layout.json`, `project.json`, license files).
- Licensing: Curated footprint geometry follows KiCad Official Library definitions (`CC-BY-SA 4.0` with KiCad design exception) accompanied by an attribution file packaged inside `src/yuanmeng_mcp/catalog/data/LICENSES/`; NEVER bundle full multi-GB `kicad-packages3D` or scraped LCSC assets.
- Acyclic cavity flow (Spec A1): `pcb_form_solve` MUST treat `kinematics_power.body_envelope.pcb_cavity_max_mm` as the hard upper bound for board length and width — never invent or exceed body cavity bounds.
- Board geometry & physical keepouts (Spec §6.4):
  - Default `1.6 mm` FR4 thickness, 4 corner M2.5 mounting holes (`drill = 2.7 mm`, keepout radius `2.8 mm`, corner inset `4.0 mm`).
  - `ESP32-S3-WROOM-1` antenna placed at an unobstructed edge with a copper/component keepout zone (`15.0 mm × 6.0 mm`, matching `mcu_esp32s3_wroom_core.json` parameter and marked for Espressif Hardware Design Guidelines verification).
  - Generate explicit 3D `MatingKeepoutBox` volumes for USB-C cable overhang, XT30/PH2.0 battery plug travel, power switch toggle, and all 8 servo headers (`vertical` = `15.0 mm` `+Z`, `right_angle` = `3.6 mm` `+Z` + `12.0 mm` outward edge travel).
  - Verify `>= 4.0 mm` unobstructed high-current corridor from each servo Buck output cap (`C_OUT_SOLID_L`/`R`) to its 4-servo header bank (`J_SRV_L0..L3` / `J_SRV_R0..R3`).
- `.kicad_pcb` disclosure (Spec B8): Every `pcb_form_solve` response MUST include a disclaimer noting that v1 exports `.kicad_pcb` without `.kicad_sch` (no schematic back-annotation in EasyEDA Pro / KiCad), alongside the `vendor_ref_pending_ee_review` banner.

## Review Focus

The five uncovered input classes or failure modes most likely to bite a real user in M2 — each pinned by an explicit test in the owning task below:
1. **Stale/failed upstream stage guard (Task 2):** Calling `pcb_form_solve` when `circuit` is `empty`, `failed`, or `stale` (e.g., after changing `kinematics_and_power_solve` without re-running `circuit_compose`) MUST return `UPSTREAM_STAGE_INVALID` naming the stale/missing stage instead of laying out an outdated netlist.
2. **Board edge-conflict & out-of-cavity rejection (Task 2, Spec B6):** Assigning `usb_c` to `"left"` (colliding with the 4 left servo headers) MUST fail with `EDGE_CONFLICT`; requesting `board_length_mm > pcb_cavity_max_mm[0]` or `<= 0` / `NaN` MUST fail cleanly with `BOARD_EXCEEDS_CAVITY` or `INVALID_INPUT` without mutating an existing valid `pcb_form`.
3. **Footprint pad-number parity with circuit nets (Task 1 & Task 3):** Every pin referenced in `netlist.json` (including multi-pad pins like `ESP32` `GND` pads `1`, `40`, `41` and `AO4407A` pads `1..8` and `USB-C` `A1_B12`/`S1..S4`) MUST map to an exact pad in `board.kicad_pcb` with matching `(net <id> "<name>")` — zero unmapped pads or silently dropped nets!
4. **Right-angle vs vertical header 3D keepout propagation (Task 2 & Task 4):** Switching `servo_pca9685_8ch_split.header_orientation` from `"vertical"` to `"right_angle"` and re-running `circuit_compose` -> `pcb_form_solve` MUST drop servo mating keepout `+Z` top height from `>= 15.0 mm` down to `<= 4.0 mm` (and shift keepout outward along `±Y`), and reflect the shorter header geometry in `pcb_assembly.step`/`.glb`.
5. **OpenCascade / `build123d` `stdout` cleanliness in live MCP `stdio` subprocess (Task 5):** Executing a live JSON-RPC `tools/call` for `pcb_form_solve` (which imports `build123d` / `OCP` and exports STEP + GLB) over `stdio` on native Windows (without `PYTHONUTF8=1`) MUST emit ONLY valid JSON-RPC lines on `stdout` with zero OpenCascade banner or warning bytes.

---

## File Structure

```text
E:\圆梦\
├── pyproject.toml                                         # Modify: add build123d>=0.14.0
├── README.md                                              # Modify: update M2 capabilities & build123d download note
├── src/yuanmeng_mcp/
│   ├── catalog/
│   │   ├── loader.py                                      # Modify: load footprints.json + validate footprint-pin parity
│   │   └── data/
│   │       ├── footprints.json                            # Create: KiCad-compatible pad/courtyard geometry for all 33 catalog components
│   │       └── LICENSES/
│   │           └── KICAD_LIBRARIES_CC_BY_SA_4.0.md        # Create: KiCad Official Library CC-BY-SA 4.0 attribution & design exception
│   ├── models/
│   │   └── catalog.py                                     # Modify: add PadGeometry, FootprintGeometry schemas
│   ├── solvers/
│   │   └── pcb_form.py                                    # Create: PcbFormInput, PlacedComponent, MatingKeepoutBox, PcbFormResult, solve_pcb_form
│   ├── exporters/
│   │   ├── __init__.py                                    # Create
│   │   ├── kicad_pcb.py                                   # Create: pure-Python KiCad 8+ S-expression writer & structural parser/validator
│   │   └── pcb_3d.py                                      # Create: build123d PCB FR4 + parametric component 3D STEP/GLB exporter (with stdout guard)
│   ├── workflow/
│   │   └── workflow_guide.md                              # Modify: add pcb_form_solve step, edge conflict & header-orientation repair rules
│   └── server.py                                          # Modify: add pcb_form_solve to YuanmengService & MCP server
└── tests/
    ├── test_footprint_catalog.py                          # Create (Task 1): footprint pad parity & CC-BY-SA license check
    ├── test_pcb_form_solver.py                            # Create (Task 2): cavity bounds, edge conflict, courtyard, 4mm corridor, keepouts, ratsnest
    ├── test_kicad_pcb_exporter.py                         # Create (Task 3): S-expression syntax/structure, 100% net & pad coverage, mounting holes, LCSC attrs
    ├── test_pcb_3d_exporter.py                            # Create (Task 4): build123d STEP & GLB export, non-empty valid geometry, vertical vs right-angle height
    └── test_mcp_server_e2e.py                             # Modify (Task 5): M1+M2 E2E linkage (USB-C rear_center->rear_right, left conflict, right-angle switch) + live stdio build123d test
```

---

### Task 1: Curated KiCad Footprint Geometry Catalog & Attribution

**Files:**
- Create: `src/yuanmeng_mcp/catalog/data/footprints.json`
- Create: `src/yuanmeng_mcp/catalog/data/LICENSES/KICAD_LIBRARIES_CC_BY_SA_4.0.md`
- Modify: `src/yuanmeng_mcp/models/catalog.py`
- Modify: `src/yuanmeng_mcp/catalog/loader.py`
- Test: `tests/test_footprint_catalog.py`

**Interfaces:**
- Consumes: `ComponentSpec` (`kicad_footprint_ref`, `footprint_pad_count`, `pins`, `courtyard_mm`) and `CatalogRepository` from M1
- Produces:
  - `PadGeometry(BaseModel)`: `pad_num: str`, `pad_type: Literal["smd", "thru_hole", "np_thru_hole"]`, `shape: Literal["rect", "roundrect", "circle", "oval"]`, `at_mm: tuple[float, float]`, `size_mm: tuple[float, float]`, `drill_mm: float | None = None`, `layers: list[str]`
  - `FootprintGeometry(BaseModel)`: `kicad_footprint_ref: str`, `description: str`, `courtyard_mm: tuple[float, float]`, `pads: list[PadGeometry]`, `license: str = "CC-BY-SA-4.0 (KiCad Library Exception)"`
  - `CatalogRepository.get_footprint(kicad_footprint_ref: str) -> FootprintGeometry`
  - Extended `CatalogRepository.validate_integrity()` checking that every `ComponentSpec.kicad_footprint_ref` resolves in `footprints.json`, `len(fp.pads) == component.footprint_pad_count`, and `{p.pad_num for p in fp.pads} == {p.pin_num for p in component.pins}`.

- [ ] **Step 1: Write failing tests in `tests/test_footprint_catalog.py`**

```python
from importlib import resources
from yuanmeng_mcp.catalog.loader import CatalogRepository


def test_every_catalog_component_has_matching_kicad_footprint_and_exact_pad_nums():
    repo = CatalogRepository.load_default()
    assert repo.validate_integrity() == []
    for comp in repo.list_components():
        fp = repo.get_footprint(comp.kicad_footprint_ref)
        assert len(fp.pads) == comp.footprint_pad_count
        assert {p.pad_num for p in fp.pads} == {p.pin_num for p in comp.pins}


def test_kicad_cc_by_sa_license_attribution_file_is_packaged():
    lic_text = (
        resources.files("yuanmeng_mcp.catalog.data.LICENSES")
        .joinpath("KICAD_LIBRARIES_CC_BY_SA_4.0.md")
        .read_text(encoding="utf-8")
    )
    assert "CC-BY-SA 4.0" in lic_text
    assert "KiCad" in lic_text
```

- [ ] **Step 2: Run test to verify it fails**

Run: `uv run pytest tests/test_footprint_catalog.py -v`
Expected: FAIL (`AttributeError` / missing `get_footprint` / missing `footprints.json`)

- [ ] **Step 3: Add `PadGeometry`/`FootprintGeometry`, author `footprints.json` + license file, and extend `CatalogRepository`**

Author accurate millimeter pad coordinates for all unique `kicad_footprint_ref` entries across the 33 components in `components.json` (including `ESP32-S3-WROOM-1` 41-pad castellation + central EPAD, `TSSOP-28` `PCA9685`, `HTSSOP-8-1EP` `TPS56628`, `SOT-23-6` `TPS562201`/`USBLC6`, `SOIC-8` `AO4407A`, `USB-C 16P` `A1_B12..S4`, `XT30PW-M`, `JST PH 2P`, `PinHeader 1x03 Vertical/Horizontal`, `SMA`/`SMB` `SS34`, `0603`/`0805`/`1206`/`SMD-Polymer`/`Inductors`/`Switches`). Add `KICAD_LIBRARIES_CC_BY_SA_4.0.md` and `CatalogRepository.get_footprint()` + `list_components()` + integrity cross-checks.

- [ ] **Step 4: Run tests to verify they pass**

Run: `uv run pytest tests/test_footprint_catalog.py tests/test_catalog_integrity.py -v`
Expected: PASS

- [ ] **Step 5: Commit**

```bash
git add src/yuanmeng_mcp/models/catalog.py src/yuanmeng_mcp/catalog/ tests/test_footprint_catalog.py
git commit -m "feat(m2): add curated KiCad footprint geometry catalog with pad parity and CC-BY-SA attribution"
```

---

### Task 2: Semantic PCB Layout Solver, 3D Plug Keepouts, 4 mm Corridor & Ratsnest Check

**Files:**
- Create: `src/yuanmeng_mcp/solvers/pcb_form.py`
- Test: `tests/test_pcb_form_solver.py`

**Interfaces:**
- Consumes: `KinematicsPowerResult` (`body_envelope.pcb_cavity_max_mm`), `ExpandedCircuit`, `CatalogRepository` (`get_component`, `get_footprint`), `DiagnosticItem`
- Produces:
  - `EdgeSlot = Literal["front", "front_center", "front_left", "front_right", "rear", "rear_center", "rear_left", "rear_right", "left", "right"]`
  - `PcbFormInput(BaseModel)`:
    - `board_length_mm: float | None = Field(default=None, gt=0, allow_inf_nan=False)`
    - `board_width_mm: float | None = Field(default=None, gt=0, allow_inf_nan=False)`
    - `board_thickness_mm: float = Field(default=1.6, gt=0, allow_inf_nan=False)`
    - `corner_radius_mm: float = Field(default=3.0, ge=0, allow_inf_nan=False)`
    - `mounting_hole_dia_mm: float = Field(default=2.7, gt=0, allow_inf_nan=False)`
    - `target_layers: Literal[2, 4] = 4`
    - `edge_assignments: dict[str, EdgeSlot] = Field(default_factory=...)` (defaults: `usb_c="rear_center"`, `power_switch="rear_left"`, `battery_conn="rear_right"`, `servo_headers_left="left"`, `servo_headers_right="right"`, `esp32_antenna="front"`)
  - `MountingHole(BaseModel)`: `id: str`, `x_mm: float`, `y_mm: float`, `drill_mm: float`, `keepout_radius_mm: float`
  - `PlacedComponent(BaseModel)`: `refdes: str`, `local_ref: str`, `block_id: str`, `component_id: str`, `kicad_footprint_ref: str`, `value: str`, `procurement_ref: str`, `x_mm: float`, `y_mm: float`, `rotation_deg: float`, `side: Literal["top", "bottom"] = "top"`, `courtyard_mm: tuple[float, float, float]`, `zone: str`
  - `MatingKeepoutBox(BaseModel)`: `refdes: str`, `label: str`, `min_xyz_mm: tuple[float, float, float]`, `max_xyz_mm: tuple[float, float, float]`, `direction: str`
  - `KeepoutZone2D(BaseModel)`: `name: str`, `x_min_mm: float`, `y_min_mm: float`, `x_max_mm: float`, `y_max_mm: float`, `reason: str`
  - `PowerCorridorReport(BaseModel)`: `rail_net: str`, `min_width_mm: float`, `passed: bool`, `corridor_rect_mm: tuple[float, float, float, float]`
  - `PcbFormResult(BaseModel)`:
    - `board_length_mm: float`, `board_width_mm: float`, `board_thickness_mm: float`, `corner_radius_mm: float`, `target_layers: Literal[2, 4]`
    - `cavity_max_mm: tuple[float, float]`
    - `mounting_holes: list[MountingHole]`
    - `placements: list[PlacedComponent]`
    - `antenna_keepout: KeepoutZone2D`
    - `mating_keepouts: list[MatingKeepoutBox]`
    - `power_corridors: list[PowerCorridorReport]`
    - `pca9685_rotation_deg: float`, `ratsnest_crossings: int`
    - `courtyard_area_ratio: float`
    - `kicad_pcb_disclaimer: str` (explicit Spec B8 note: no `.kicad_sch` back-annotation)
    - `verification_banner: str`
    - `errors: list[DiagnosticItem]`, `warnings: list[DiagnosticItem]`
  - `solve_pcb_form(inp: PcbFormInput, kinematics: KinematicsPowerResult | None, circuit: ExpandedCircuit | None, catalog: CatalogRepository, circuit_stage_status: str = "valid") -> PcbFormResult`

- [ ] **Step 1: Write failing tests in `tests/test_pcb_form_solver.py`**

```python
from yuanmeng_mcp.catalog.loader import CatalogRepository
from yuanmeng_mcp.models.project import RobotSpecInput
from yuanmeng_mcp.solvers.circuit import CircuitComposeInput, compose_circuit
from yuanmeng_mcp.solvers.kinematics import KinematicsInput, solve_kinematics_and_power
from yuanmeng_mcp.solvers.pcb_form import PcbFormInput, solve_pcb_form


def test_stale_or_missing_upstream_returns_upstream_stage_invalid(tmp_path):
    # Review Focus #1
    catalog = CatalogRepository.load_default()
    res = solve_pcb_form(PcbFormInput(), None, None, catalog)
    assert any(e.code == "UPSTREAM_STAGE_INVALID" for e in res.errors)


def test_default_pcb_form_fits_cavity_has_zero_overlaps_and_4mm_corridors(tmp_path):
    # Happy path: fits inside pcb_cavity_max_mm, 0 courtyard overlaps, 4 M2.5 holes,
    # both L/R 4mm power corridors pass, antenna keepout present, 8 servo mating keepouts (+Z >= 15mm)
    ...
    assert res.errors == []
    assert res.board_length_mm <= kin.body_envelope.pcb_cavity_max_mm[0]
    assert res.board_width_mm <= kin.body_envelope.pcb_cavity_max_mm[1]
    assert len(res.mounting_holes) == 4
    assert all(c.passed and c.min_width_mm >= 4.0 for c in res.power_corridors)
    servo_keepouts = [k for k in res.mating_keepouts if k.label.startswith("J_SRV")]
    assert len(servo_keepouts) == 8
    assert max(k.max_xyz_mm[2] for k in servo_keepouts) >= 15.0


def test_edge_conflict_usb_on_left_and_oversize_board_rejected(tmp_path):
    # Review Focus #2 & Spec B6 negative test
    res_conflict = solve_pcb_form(
        PcbFormInput(edge_assignments={"usb_c": "left"}), kin, circ, catalog
    )
    assert any(e.code == "EDGE_CONFLICT" for e in res_conflict.errors)

    res_big = solve_pcb_form(
        PcbFormInput(board_length_mm=kin.body_envelope.pcb_cavity_max_mm[0] + 10.0),
        kin, circ, catalog,
    )
    assert any(e.code == "BOARD_EXCEEDS_CAVITY" for e in res_big.errors)


def test_right_angle_headers_drop_z_keepout_and_shift_outward(tmp_path):
    # Review Focus #4
    circ_ra = compose_circuit(
        CircuitComposeInput(
            block_ids=MANDATORY_BLOCKS,
            block_params={"servo_pca9685_8ch_split": {"header_orientation": "right_angle"}},
        ),
        kin, catalog, tmp_path,
    ).circuit
    res_ra = solve_pcb_form(PcbFormInput(), kin, circ_ra, catalog)
    assert res_ra.errors == []
    servo_keepouts = [k for k in res_ra.mating_keepouts if k.label.startswith("J_SRV")]
    assert max(k.max_xyz_mm[2] for k in servo_keepouts) <= 5.5  # 1.6mm board + ~3.6mm RA plug
    assert any(k.min_xyz_mm[1] < 0.0 or k.max_xyz_mm[1] > res_ra.board_width_mm for k in servo_keepouts)
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `uv run pytest tests/test_pcb_form_solver.py -v`
Expected: FAIL (`ModuleNotFoundError: No module named 'yuanmeng_mcp.solvers.pcb_form'`)

- [ ] **Step 3: Implement `src/yuanmeng_mcp/solvers/pcb_form.py`**

Implement deterministic board coordinate system (`X` along length `0..L` front=`L`, rear=`0`; `Y` along width `0..W` right=`0`, left=`W`, board top face `Z = board_thickness_mm`):
- Upstream guard checking `kinematics`, `circuit`, and `circuit_stage_status == "valid"`.
- Edge conflict checker preventing multiple edge-exclusive groups on the same edge slot (specifically catching `usb_c` on `"left"`/`"right"` occupied by servo banks, or colliding `"rear_*"` slots).
- Deterministic zone placement: 4 corner M2.5 holes -> rear connectors (`usb_c`, `power_switch`, `battery_conn`, respecting `"rear_center"` / `"rear_right"` / `"rear_left"` shifts cleanly!) -> left/right 4-servo header banks -> `ESP32-S3` at `esp32_antenna` edge with `15.0 × 6.0 mm` keepout -> left/right servo Buck blocks inboard of servo headers -> `PCA9685` centered with `0°/90°/180°/270°` ratsnest crossing minimization -> remaining block components packed in non-overlapping shelf rows inside interior free zones.
- Strict pairwise 2D courtyard & mounting-hole & antenna-keepout AABB overlap verification (`COURTYARD_OVERLAP`).
- Exact 3D `MatingKeepoutBox` generation for every component with `mating_keepout_mm` (rotating plug boxes by component orientation).
- `>= 4.0 mm` clear corridor validation from each servo Buck output cap to its 4-servo header bank (`POWER_CORRIDOR_BLOCKED`), plus density ratio warning (`< 2.0` for 2-layer, `< 1.5` for 4-layer).

- [ ] **Step 4: Run tests to verify they pass**

Run: `uv run pytest tests/test_pcb_form_solver.py -v`
Expected: PASS

- [ ] **Step 5: Commit**

```bash
git add src/yuanmeng_mcp/solvers/pcb_form.py tests/test_pcb_form_solver.py
git commit -m "feat(m2): implement semantic PCB form solver with 3D keepouts, 4mm corridors, and edge checks"
```

---

### Task 3: Pure-Python KiCad 8+ `.kicad_pcb` Exporter & S-Expression Structural Validator

**Files:**
- Create: `src/yuanmeng_mcp/exporters/__init__.py`
- Create: `src/yuanmeng_mcp/exporters/kicad_pcb.py`
- Test: `tests/test_kicad_pcb_exporter.py`

**Interfaces:**
- Consumes: `PcbFormResult` (Task 2), `ExpandedCircuit` (M1), `CatalogRepository` (`get_footprint`, Task 1)
- Produces:
  - `export_kicad_pcb(pcb: PcbFormResult, circuit: ExpandedCircuit, catalog: CatalogRepository, output_path: Path) -> Path` (writes UTF-8 KiCad 8+ `(version 20240108)` `.kicad_pcb` with deterministic UUIDs, standard layer table including `In1.Cu`/`In2.Cu` when `target_layers == 4`, all `(net idx name)` entries, closed rounded `Edge.Cuts` outline, 4 M2.5 mounting-hole footprints, and every placed component footprint with `(property "Reference" ...)`, `(property "Value" ...)`, `(property "LCSC" ...)`, `F.CrtYd` rect, and pad `(net idx name)` bindings)
  - `validate_kicad_pcb_text(content: str, expected_refdes: set[str], expected_nets: set[str]) -> list[str]` (pure-Python S-expression tokenizer/parser checking balanced parens, root `kicad_pcb`, `Edge.Cuts` segments forming closed outline, 100% expected RefDes presence, 100% expected net coverage across pads, and zero undefined net indices).

- [ ] **Step 1: Write failing tests in `tests/test_kicad_pcb_exporter.py`**

```python
from pathlib import Path
from yuanmeng_mcp.exporters.kicad_pcb import export_kicad_pcb, validate_kicad_pcb_text


def test_export_kicad_pcb_produces_valid_sexpr_with_full_net_and_pad_coverage(tmp_path: Path):
    # Review Focus #3: every component, every net, every connected pin pad mapped cleanly
    out = export_kicad_pcb(pcb, circuit, catalog, tmp_path / "board.kicad_pcb")
    text = out.read_text(encoding="utf-8")
    issues = validate_kicad_pcb_text(
        text,
        expected_refdes={c.refdes for c in circuit.components},
        expected_nets={n.name for n in circuit.nets},
    )
    assert issues == []
    assert '(version 20240108)' in text
    assert '(layer "Edge.Cuts")' in text
    assert '(property "LCSC"' in text
    assert '(44 "Edge.Cuts" user)' in text


def test_validate_kicad_pcb_catches_unbalanced_parens_and_missing_net():
    issues = validate_kicad_pcb_text("(kicad_pcb (net 0 \"\")", {"U1"}, {"+3V3"})
    assert len(issues) > 0
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `uv run pytest tests/test_kicad_pcb_exporter.py -v`
Expected: FAIL (`ModuleNotFoundError: No module named 'yuanmeng_mcp.exporters'`)

- [ ] **Step 3: Implement `src/yuanmeng_mcp/exporters/__init__.py` and `src/yuanmeng_mcp/exporters/kicad_pcb.py`**

Implement deterministic KiCad 8+ coordinate mapping (KiCad PCB Y-axis points downward: `kicad_y = pcb.board_width_mm - y_mm`, offset to clean `(100.0, 100.0)` sheet origin), deterministic UUID5 generation per element (guarantees byte-identical output on repeated calls!), exact `pin_num` lookup from `circuit.pin_rows` so multi-pad pins (`ESP32` pins `1`/`40`/`41`, `AO4407A` `1..8`, `USB-C` `S1..S4`) bind every single pad to its exact `(net idx name)`, rounded corner arcs (`gr_arc`) + straight edges (`gr_line`) on `Edge.Cuts`, 4 NPTH mounting hole footprints, and the S-expression structural validator.

- [ ] **Step 4: Run tests to verify they pass**

Run: `uv run pytest tests/test_kicad_pcb_exporter.py -v`
Expected: PASS

- [ ] **Step 5: Commit**

```bash
git add src/yuanmeng_mcp/exporters/__init__.py src/yuanmeng_mcp/exporters/kicad_pcb.py tests/test_kicad_pcb_exporter.py
git commit -m "feat(m2): add pure-Python KiCad 8+ .kicad_pcb exporter and S-expression validator"
```

---

### Task 4: `build123d` 3D PCB Assembly Exporter (`pcb_assembly.step` & `pcb_assembly.glb`)

**Files:**
- Modify: `pyproject.toml` (add `build123d>=0.14.0`)
- Modify: `README.md` (note `build123d`/`OCP` initial download size & M2 artifacts)
- Create: `src/yuanmeng_mcp/exporters/pcb_3d.py`
- Test: `tests/test_pcb_3d_exporter.py`

**Interfaces:**
- Consumes: `PcbFormResult` (Task 2)
- Produces:
  - `Pcb3DExportResult(BaseModel)`: `step_path: str`, `glb_path: str`, `overall_bbox_mm: tuple[float, float, float]`, `max_z_mm: float`, `part_count: int`
  - `export_pcb_3d(pcb: PcbFormResult, output_dir: Path) -> Pcb3DExportResult`:
    - Wraps `build123d` import and CAD export inside a stdout-suppression/redirection context (`contextlib.redirect_stdout(sys.stderr)` so ZERO bytes ever leak onto MCP `stdout`!).
    - Builds `1.6 mm` FR4 green substrate with corner fillets (`corner_radius_mm`) and 4 subtracted M2.5 mounting holes.
    - Builds labeled, color-coded parametric 3D bodies for all placed components (`ESP32-S3` metallic shield + PCB antenna section, `USB-C` shell, `XT30`/`PH2.0` housing, 8× vertical or right-angle `1x3P` headers with pins, shielded inductors, polymer bulk caps, switches, ICs, SMD passives) using each placement's exact `(x_mm, y_mm, rotation_deg, courtyard_mm)`.
    - Exports `output_dir / "pcb_assembly.step"` (`export_step`) and `output_dir / "pcb_assembly.glb"` (`export_gltf(..., binary=True, linear_deflection=0.05, angular_deflection=0.2)`).

- [ ] **Step 1: Add `build123d>=0.14.0` to `pyproject.toml`, run `uv sync --dev`, and write failing tests in `tests/test_pcb_3d_exporter.py`**

```python
import contextlib
import io
from pathlib import Path
from yuanmeng_mcp.exporters.pcb_3d import export_pcb_3d


def test_export_pcb_3d_writes_valid_step_glb_and_keeps_stdout_clean(tmp_path: Path):
    out_buf = io.StringIO()
    with contextlib.redirect_stdout(out_buf):
        res = export_pcb_3d(pcb_vert, tmp_path)
    assert out_buf.getvalue() == ""
    step_file = Path(res.step_path)
    glb_file = Path(res.glb_path)
    assert step_file.exists() and step_file.stat().st_size > 5000
    assert "ISO-10303-21;" in step_file.read_text(encoding="utf-8", errors="ignore")[:200]
    assert glb_file.exists() and glb_file.stat().st_size > 2000
    assert glb_file.read_bytes()[:4] == b"glTF"


def test_right_angle_headers_reduce_3d_pcb_max_z_height(tmp_path: Path):
    # Review Focus #4
    res_vert = export_pcb_3d(pcb_vert, tmp_path / "vert")
    res_ra = export_pcb_3d(pcb_ra, tmp_path / "ra")
    assert res_ra.max_z_mm < res_vert.max_z_mm
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `uv run pytest tests/test_pcb_3d_exporter.py -v`
Expected: FAIL (`ModuleNotFoundError: No module named 'yuanmeng_mcp.exporters.pcb_3d'`)

- [ ] **Step 3: Implement `src/yuanmeng_mcp/exporters/pcb_3d.py` and update `README.md`**

Implement `export_pcb_3d` with lazy `build123d` import wrapped in `redirect_stdout(sys.stderr)`, green FR4 substrate + mounting holes + clean parametric bodies for every placed component category, exporting both STEP and binary GLB cleanly (ensuring `export_step` and `export_gltf` work cleanly on Chinese Windows paths such as `E:\圆梦\projects\...` — test UTF-8 path handling explicitly; if OCC C++ writer chokes on non-ASCII Windows paths, write to an ASCII temp file via `tempfile.TemporaryDirectory` and move atomically via `shutil.move`!).

- [ ] **Step 4: Run tests to verify they pass**

Run: `uv run pytest tests/test_pcb_3d_exporter.py -v`
Expected: PASS

- [ ] **Step 5: Commit**

```bash
git add pyproject.toml README.md src/yuanmeng_mcp/exporters/pcb_3d.py tests/test_pcb_3d_exporter.py
git commit -m "feat(m2): add build123d 3D PCB STEP/GLB exporter with stdout isolation"
```

---

### Task 5: Wire `pcb_form_solve` into MCP Server, Workflow Guide & Full M1+M2 Live E2E Tests

**Files:**
- Modify: `src/yuanmeng_mcp/workflow/workflow_guide.md`
- Modify: `src/yuanmeng_mcp/server.py`
- Modify: `tests/test_mcp_server_e2e.py`

**Interfaces:**
- Consumes: `solve_pcb_form` (Task 2), `export_kicad_pcb` (Task 3), `export_pcb_3d` (Task 4), `ProjectStore` (M1)
- Produces:
  - `YuanmengService.pcb_form_solve(project_id: str, board_length_mm: float | None = None, board_width_mm: float | None = None, corner_radius_mm: float = 3.0, mounting_hole_dia_mm: float = 2.7, target_layers: int = 4, edge_assignments: dict[str, str] | None = None) -> dict[str, Any]`
    - Validates `project_id` and `PcbFormInput` BEFORE mutating `"pcb_form"` (returning `INVALID_INPUT` cleanly on malformed inputs).
    - Reconstructs upstream `kinematics_power` & `circuit` (passing `circuit_stage_status` so stale/failed/empty upstream returns `UPSTREAM_STAGE_INVALID`).
    - When `solve_pcb_form` has zero errors, writes `artifacts/pcb/pcb_layout.json`, `board.kicad_pcb`, `pcb_assembly.step`, and `pcb_assembly.glb`, persists `"pcb_form"` stage in `ProjectStore` (staling `"mech_assembly"` / `"preview_export"` if populated), and returns structured summary including `artifact_paths`, `mating_keepouts`, `power_corridors`, `kicad_pcb_disclaimer`, `verification_banner`, `errors`, `warnings`.
  - MCP Tool `pcb_form_solve` registered on `create_mcp_server(...)`.
  - Updated `workflow_guide.md` (`catalog_query -> kinematics_and_power_solve -> circuit_compose -> pcb_form_solve`, edge-conflict & vertical/right-angle header repair rules, `.kicad_pcb` disclaimer).

- [ ] **Step 1: Add failing M1+M2 E2E & live `stdio` subprocess tests to `tests/test_mcp_server_e2e.py`**

Add tests covering:
- `test_m1_m2_e2e_usb_edge_linkage_and_left_edge_conflict(tmp_path)`:
  1. Run `kinematics_and_power_solve` + `circuit_compose` + `pcb_form_solve` (default `usb_c="rear_center"`) -> valid, all 4 PCB artifacts exist (`board.kicad_pcb`, `pcb_assembly.step`, `pcb_assembly.glb`, `pcb_layout.json`), `kicad_pcb_disclaimer` present.
  2. Positive linkage (Spec B6): move `usb_c` from `"rear_center"` to `"rear_right"` (swapping `battery_conn` to `"rear_center"`) -> succeeds with updated USB-C X/Y placement and incremented `revision == 2`.
  3. Negative test (Spec B6): attempt `usb_c="left"` -> returns `EDGE_CONFLICT` error.
  4. Upstream stale test (Review Focus #1): upgrade servo `mg90s -> mg92b` in `kinematics_and_power_solve` -> `project_status` marks BOTH `circuit` and `pcb_form` `"stale"`, and calling `pcb_form_solve` before re-running `circuit_compose` returns `UPSTREAM_STAGE_INVALID`.
- Extend `test_mcp_stdio_subprocess_emits_only_valid_jsonrpc_on_stdout` (Review Focus #5, without `PYTHONUTF8=1`): add a live `tools/call` for `pcb_form_solve` over `stdio`, verifying zero stray OpenCascade/`build123d` bytes on `stdout` and verifying `board.kicad_pcb`, `pcb_assembly.step`, and `pcb_assembly.glb` are created on disk!

- [ ] **Step 2: Run tests to verify they fail**

Run: `uv run pytest tests/test_mcp_server_e2e.py -v`
Expected: FAIL (`AttributeError: 'YuanmengService' object has no attribute 'pcb_form_solve'`)

- [ ] **Step 3: Update `workflow_guide.md` and implement `pcb_form_solve` in `src/yuanmeng_mcp/server.py`**

Wire `pcb_form_solve` cleanly into `YuanmengService` and `create_mcp_server`, ensuring all errors are structured `DiagnosticItem` payloads, `board.kicad_pcb` + STEP + GLB + `pcb_layout.json` are written atomically in UTF-8, and `workflow_guide.md` stays single-source for `instructions` and `design_robot`.

- [ ] **Step 4: Run full test suite & wheel cleanliness check**

Run: `uv run pytest -v`
Expected: PASS (all M1 + M2 tests passing, 0 warnings, including live Windows `stdio` `build123d` test and dev-only `elkjs` CI check)
Also verify `uv build --wheel` includes `footprints.json` and `LICENSES/KICAD_LIBRARIES_CC_BY_SA_4.0.md`, excludes `tests/elk_ci`, and remove `dist/` afterward.

- [ ] **Step 5: Commit**

```bash
git add src/yuanmeng_mcp/workflow/workflow_guide.md src/yuanmeng_mcp/server.py tests/test_mcp_server_e2e.py
git commit -m "feat(m2): expose pcb_form_solve MCP tool with KiCad/3D exports and live stdio verification"
```

---

## Self-Review Check (Completed)

- **Spec coverage (M2):** Curated KiCad footprint subset + CC-BY-SA 4.0 attribution (Task 1), upstream `pcb_cavity_max_mm` hard bound + semantic edge layout + edge-conflict guard + 2D courtyard check + 3D mating plug keepouts + 4 mm high-current corridors + ratsnest orientation scoring (Task 2), pure-Python KiCad 8+ `.kicad_pcb` exporter + S-expression structural validator + no-back-annotation disclosure (Task 3), `build123d` 1.6 mm FR4 + mounting holes + parametric components STEP/GLB export with `stdout` isolation and Chinese-path safety (Task 4), MCP tool wiring + updated single-source workflow + live `stdio` E2E verification (Task 5).
- **Type consistency:** Verified `FootprintGeometry`/`PadGeometry` (Task 1), `PcbFormInput`/`PcbFormResult`/`MatingKeepoutBox`/`PlacedComponent` (Task 2), `export_kicad_pcb`/`validate_kicad_pcb_text` (Task 3), `export_pcb_3d`/`Pcb3DExportResult` (Task 4), and `YuanmengService.pcb_form_solve` (Task 5) match cleanly across all `Consumes`/`Produces` blocks.
- **Review Focus:** All 5 M2 failure modes (stale upstream bypass, edge conflict & oversize rejection, multi-pad net coverage parity, vertical-to-right-angle keepout height drop, and `build123d`/`OCP` `stdout` pollution in live Windows `stdio` subprocess) are pinned by explicit tests in Tasks 1–5.
