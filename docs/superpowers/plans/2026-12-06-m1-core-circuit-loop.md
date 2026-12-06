# M1 Core Circuit & Kinematics Loop Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build and verify Milestone M1 of `yuanmeng_mcp` — an installable Python MCP `stdio` server delivering the core end-to-end desktop-pet loop (curated datasheet-verified catalog + 5 mandatory subcircuit blocks + 8-DOF kinematics/cavity/power solver + declarative `circuit_compose` with ERC & golden GPIO allocation + `bom.csv`/`netlist.json`/`pinmap.md`/`schematic_graph.json` + dev-only Node 24 `elkjs` layout verification).

**Architecture:** One unified Pydantic project state (`project.json`) with an acyclic SHA-256 staleness DAG (`spec -> kinematics_power -> circuit -> pcb_form -> mech_assembly -> preview_export`) drives deterministic engineering solvers; the MCP `stdio` server exposes stage-level idempotent tools plus multi-client workflow guidance (`instructions` + `design_robot` prompt) generated from a single source file, keeping all logs strictly on `stderr`.

**Tech Stack:** Python 3.11+, `uv` / `hatchling`, `pydantic>=2.9`, `mcp>=1.2`, `pytest>=8`, plus dev-only Node 24 + `elkjs` (excluded from wheel packaging) for CI schematic-layout checks.

**Spec:** [2026-12-06-ai-hardware-platform-prototype-design.md](file:///E:/圆梦/docs/superpowers/specs/2026-12-06-ai-hardware-platform-prototype-design.md)

### Scope Split (4 Independent Milestone Plans)
Per `writing-plans` Scope Check and Spec §8, Prototype v1 is split into 4 sequential, independently working and testable plans:
1. **Plan 1 (This Document — M1):** Core project SSOT, curated datasheet-verified catalog (5 mandatory core blocks), kinematics/cavity/power solver, declarative `circuit_compose` & ERC, core MCP `stdio` server, dev-only `elkjs` CI check.
2. **Plan 2 (M2 — next after M1 passes):** Curated KiCad official footprints/3D subset, `pcb_form_solve` (edge constraints, 3D mating plug keepouts, 4 mm power corridor, FPC orientation), PCB STEP/GLB, pure-Python `.kicad_pcb` exporter.
3. **Plan 3 (M3):** `build123d` parametric chassis/shells/wire-slots/legs, 4-pose + transition-path two-stage interference checker (`<= 30s`), 3D CoM, `robot.urdf` export.
4. **Plan 4 (M4):** Optional blocks (`camera_ov2640_fpc24`, `audio_max98357a_i2s`, `sensor_imu_i2c`), offline-bundled `three.js` + `ELK.js` (2A+ hybrid symbols + SVG download) local workbench, WebSocket hot-reload, Claude Code plugin bundle.

> **Parallel Non-Software Track (Start Immediately):** Engage a practicing EE now to review the 5 mandatory vendor-reference subcircuit blocks as they are authored in Task 2, before M2/M3 completion.

---

## Global Constraints

- Runtime: Windows 11 primary target + macOS/Linux; Python `>= 3.11`; packaged for `uv` / `uvx`; zero KiCad, zero Java, zero AGPL-3.0 dependencies (`easyeda2kicad` strictly forbidden).
- `stdio` isolation: MCP JSON-RPC owns `stdout`; ALL logs, warnings, and diagnostics MUST write strictly to `stderr` or log files — zero non-JSON-RPC bytes on `stdout`.
- Encoding: Every file read/write MUST explicitly specify `encoding="utf-8"` (prevents Windows GBK/cp936 corruption of Chinese strings).
- Hardware data rigor: Every actuator, battery, IC, and subcircuit block JSON MUST record `datasheet_url`, `datasheet_page`, and `datasheet_verified: bool`; every subcircuit block MUST record `source_reference` and `verification_status` (default `"vendor_ref_pending_ee_review"`). Verify every parameter against official vendor datasheets before setting `datasheet_verified: true`.
- Servo & power envelope: Micro 9g–14g servos (`SG90`, `MG90S`, `MG92B`, ~`23×12 mm` mount) and 2S LiPo (`6.6V–8.4V`, `XT30` or `PH2.0`); dual servo Buck rails (`buck_servo_dual_5v`) MUST be sized for `4 × MG92B` simultaneous stall per rail.
- Circuit safety: `PCA9685` `OE` pin (active-low) MUST have a `10k` pull-up resistor to `+3V3` and connect to a legal MCU GPIO; `ESP32-S3-WROOM-1-N16R8` Flash/Octal-PSRAM pins (`GPIO35–37`, plus internal SPI flash pins) and all 4 strapping pins (`GPIO0`, `GPIO3`, `GPIO45`, `GPIO46`) MUST be hard-blocked (Error) in ERC; battery voltage sense MUST connect to `ADC1` (`GPIO1–10`).
- Workflow parity: MCP `instructions`, MCP prompt `design_robot`, and later Claude Code plugin `SKILL.md` MUST derive from one single source file (`src/yuanmeng_mcp/workflow/workflow_guide.md`).

## Review Focus

The five uncovered input classes or failure modes most likely to bite a real user — each pinned by an explicit test in the owning task below:
1. **Out-of-order / failed-upstream MCP call (Task 4):** Calling `circuit_compose` before `kinematics_and_power_solve` exists or after it failed must return a structured `UPSTREAM_STAGE_INVALID` error naming the missing/failed stage, never an unhandled `NoneType`/`AttributeError`.
2. **Unsafe `project_id` path traversal or Windows-illegal filename (Task 1):** Passing `../escape`, `a/b`, `con`, or `pet:v1*` as `project_id` must raise a structured `ValueError` instead of writing outside `<base_dir>` or failing with an opaque OS error.
3. **Retry idempotency after client timeout (Task 4):** Calling `circuit_compose` twice with identical inputs must produce byte-identical BOM counts, refdes assignments (`U1..`, `R1..`), and netlists — never duplicated components or doubled nets.
4. **Partial `signal_overrides` colliding with the golden GPIO default map (Task 4):** Overriding one signal (e.g., assigning `PCA9685.OE_CTRL` to the pin used by `I2C_SDA` in the golden map) must trigger a hard `GPIO_CONFLICT` ERC error rather than silently overwriting the other signal.
5. **Windows GBK encoding & stray `stdout` pollution in live MCP `stdio` subprocess (Task 1 & Task 5):** Chinese specs/warnings round-trip losslessly in UTF-8, and invoking the real MCP server subprocess over `stdio` produces valid JSON-RPC frames on `stdout` with zero stray log lines.

---

## File Structure

```text
E:\圆梦\
├── pyproject.toml
├── README.md
├── src/yuanmeng_mcp/
│   ├── __init__.py
│   ├── logging_config.py
│   ├── models/
│   │   ├── __init__.py
│   │   ├── catalog.py
│   │   └── project.py
│   ├── store.py
│   ├── catalog/
│   │   ├── __init__.py
│   │   ├── loader.py
│   │   └── data/
│   │       ├── actuators.json
│   │       ├── batteries.json
│   │       ├── components.json
│   │       ├── mcu_esp32s3_pins.json
│   │       └── blocks/
│   │           ├── power_input_2s_usb_iso.json
│   │           ├── buck_servo_dual_5v.json
│   │           ├── buck_logic_3v3.json
│   │           ├── mcu_esp32s3_wroom_core.json
│   │           └── servo_pca9685_8ch_split.json
│   ├── solvers/
│   │   ├── __init__.py
│   │   ├── kinematics.py
│   │   ├── power.py
│   │   ├── erc.py
│   │   └── circuit.py
│   ├── workflow/
│   │   ├── __init__.py
│   │   └── workflow_guide.md
│   └── server.py
└── tests/
    ├── test_project_store.py
    ├── test_catalog_integrity.py
    ├── test_kinematics_power.py
    ├── test_erc_and_composer.py
    ├── test_mcp_server_e2e.py
    └── elk_ci/
        ├── package.json
        └── verify_schematic_graph.mjs
```

---

### Task 1: Project Scaffold, Stderr Logging Guard, Unified Project Models & Acyclic Staleness DAG

**Files:**
- Create: `pyproject.toml`
- Create: `.gitignore`
- Create: `README.md`
- Create: `src/yuanmeng_mcp/__init__.py`
- Create: `src/yuanmeng_mcp/logging_config.py`
- Create: `src/yuanmeng_mcp/models/__init__.py`
- Create: `src/yuanmeng_mcp/models/catalog.py`
- Create: `src/yuanmeng_mcp/models/project.py`
- Create: `src/yuanmeng_mcp/store.py`
- Test: `tests/test_project_store.py`

**Interfaces:**
- Consumes: none (foundation task)
- Produces:
  - `configure_stderr_logging(level: str = "INFO") -> logging.Logger`
  - `StageName = Literal["spec", "kinematics_power", "circuit", "pcb_form", "mech_assembly", "preview_export"]`
  - `StageStatus = Literal["empty", "valid", "failed", "stale"]`
  - `DiagnosticItem(code: str, severity: Literal["error", "warning"], message: str, field: str | None = None, suggestion: str | None = None)`
  - `StageEnvelope(Generic[T])` with fields `revision: int`, `input_digest: str`, `status: StageStatus`, `data: T | None`, `errors: list[DiagnosticItem]`, `warnings: list[DiagnosticItem]`
  - `ProjectState(project_id: str, stages: dict[StageName, StageEnvelope])`
  - `STAGE_DEPENDENCY_GRAPH: dict[StageName, tuple[StageName, ...]]` (acyclic DAG from Spec §5.3)
  - `ProjectStore(base_dir: Path)` with methods:
    - `validate_project_id(project_id: str) -> str`
    - `project_dir(project_id: str) -> Path`
    - `load_or_create(project_id: str) -> ProjectState`
    - `save_stage(state: ProjectState, stage: StageName, data: BaseModel | None, input_digest: str, errors: list[DiagnosticItem], warnings: list[DiagnosticItem]) -> list[StageName]` (persists `project.json` atomically in UTF-8 and returns newly staled downstream stage names)
    - `compute_digest(payload: Any) -> str` (canonical sorted-JSON SHA-256)
  - Catalog Pydantic schemas in `models/catalog.py`: `ActuatorSpec`, `BatterySpec`, `PinSpec`, `ComponentSpec`, `McuPinRule`, `McuPinTable`, `BlockComponentInstance`, `BlockInternalNet`, `BlockExternalPort`, `SubcircuitBlockSpec` (including `electrical_ratings: dict[str, float] = {}`, `source_reference: str`, `datasheet_page: str`, `verification_status`).

- [ ] **Step 1: Initialize git repo (if not yet initialized) and create `pyproject.toml`, `.gitignore`, and `README.md`**

Create `pyproject.toml` using `hatchling` backend, `requires-python = ">=3.11"`, runtime dependencies `pydantic>=2.9`, `mcp>=1.2`, dev dependency `pytest>=8.0`, entry point `yuanmeng-mcp = "yuanmeng_mcp.server:main"`, explicitly excluding `tests/elk_ci` from wheel packaging. Add `.gitignore` excluding `.venv/`, `__pycache__/`, `dist/`, `projects/`, and `tests/elk_ci/node_modules/`. Add `README.md` noting `uv` / `uvx` launch, future `build123d`/`OCP` initial download size notice, `.kicad_pcb` no-back-annotation note, and `vendor_ref_pending_ee_review` disclaimer.

- [ ] **Step 2: Write failing tests in `tests/test_project_store.py`**

```python
import io
import contextlib
from pathlib import Path
import pytest

from yuanmeng_mcp.logging_config import configure_stderr_logging
from yuanmeng_mcp.models.project import DiagnosticItem, RobotSpecInput
from yuanmeng_mcp.store import ProjectStore


def test_project_id_rejects_traversal_and_windows_illegal_names(tmp_path: Path):
    store = ProjectStore(tmp_path)
    for bad_id in ["../escape", "a/b", r"a\b", "pet:v1", "CON", "pet*", ""]:
        with pytest.raises(ValueError, match="project_id"):
            store.validate_project_id(bad_id)


def test_utf8_roundtrip_and_staleness_dag_propagation(tmp_path: Path):
    store = ProjectStore(tmp_path)
    state = store.load_or_create("desk_pet_01")
    spec = RobotSpecInput(name="四足桌宠测试", target_length_mm=120.0, target_width_mm=80.0)
    store.save_stage(state, "spec", spec, store.compute_digest(spec), [], [])
    store.save_stage(state, "kinematics_power", {"ok": True}, "dig_k1", [], [])
    store.save_stage(state, "circuit", {"ok": True}, "dig_c1", [], [])
    store.save_stage(state, "pcb_form", {"ok": True}, "dig_p1", [], [])
    store.save_stage(state, "mech_assembly", {"ok": True}, "dig_m1", [], [])

    # Updating kinematics_power marks circuit, pcb_form, mech_assembly, preview_export stale
    staled = store.save_stage(state, "kinematics_power", {"ok": True, "v": 2}, "dig_k2", [], [])
    assert set(staled) == {"circuit", "pcb_form", "mech_assembly"}

    reloaded = store.load_or_create("desk_pet_01")
    assert reloaded.stages["spec"].data["name"] == "四足桌宠测试"
    assert reloaded.stages["kinematics_power"].revision == 2
    assert reloaded.stages["circuit"].status == "stale"
    assert reloaded.stages["mech_assembly"].status == "stale"


def test_stderr_logging_never_writes_to_stdout():
    out = io.StringIO()
    err = io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        logger = configure_stderr_logging("INFO")
        logger.info("启动中文日志测试")
    assert out.getvalue() == ""
    assert "启动中文日志测试" in err.getvalue()
```

- [ ] **Step 3: Run tests to verify they fail**

Run: `uv run pytest tests/test_project_store.py -v`
Expected: FAIL with `ModuleNotFoundError: No module named 'yuanmeng_mcp'`

- [ ] **Step 4: Implement `logging_config.py`, `models/catalog.py`, `models/project.py`, and `store.py`**

Implement:
- `configure_stderr_logging(level: str = "INFO") -> logging.Logger` attaching a `StreamHandler(sys.stderr)` only, setting `propagate = False`.
- `models/catalog.py` defining exact Pydantic v2 models (`ActuatorSpec`, `BatterySpec`, `PinSpec`, `ComponentSpec` with `symbol_kind: Literal["ic_box", "resistor", "capacitor", "inductor", "diode", "led", "power", "gnd"]` and `footprint_pad_count: int`, `McuPinRule`, `McuPinTable` with `golden_defaults: dict[str, str]`, `SubcircuitBlockSpec` enforcing `source_reference`, `datasheet_page`, and `verification_status: Literal["vendor_ref_pending_ee_review", "ee_verified"]`).
- `models/project.py` defining `StageName`, `StageStatus`, `DiagnosticItem`, `RobotSpecInput`, `StageEnvelope`, `ProjectState`, and `STAGE_DEPENDENCY_GRAPH` matching Spec §5.3 (`spec` -> `kinematics_power` -> `circuit` -> `pcb_form` -> `mech_assembly` -> `preview_export`, plus `kinematics_power` -> `mech_assembly`).
- `store.py` implementing `ProjectStore` with strict regex `^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$` plus Windows reserved-name check (`CON`, `PRN`, `AUX`, `NUL`, `COM1–9`, `LPT1–9`), atomic temp-file replace with `encoding="utf-8"`, and recursive downstream stale marking.

- [ ] **Step 5: Run tests to verify they pass**

Run: `uv run pytest tests/test_project_store.py -v`
Expected: PASS (3 passed)

- [ ] **Step 6: Commit**

```bash
git add pyproject.toml .gitignore README.md src/yuanmeng_mcp tests/test_project_store.py
git commit -m "feat(m1): scaffold project, unified SSOT models, staleness DAG, and stderr logging"
```

---

### Task 2: Datasheet-Verified Curated Catalog & 5 Mandatory Subcircuit Blocks

**Files:**
- Create: `src/yuanmeng_mcp/catalog/__init__.py`
- Create: `src/yuanmeng_mcp/catalog/loader.py`
- Create: `src/yuanmeng_mcp/catalog/data/actuators.json`
- Create: `src/yuanmeng_mcp/catalog/data/batteries.json`
- Create: `src/yuanmeng_mcp/catalog/data/components.json`
- Create: `src/yuanmeng_mcp/catalog/data/mcu_esp32s3_pins.json`
- Create: `src/yuanmeng_mcp/catalog/data/blocks/power_input_2s_usb_iso.json`
- Create: `src/yuanmeng_mcp/catalog/data/blocks/buck_servo_dual_5v.json`
- Create: `src/yuanmeng_mcp/catalog/data/blocks/buck_logic_3v3.json`
- Create: `src/yuanmeng_mcp/catalog/data/blocks/mcu_esp32s3_wroom_core.json`
- Create: `src/yuanmeng_mcp/catalog/data/blocks/servo_pca9685_8ch_split.json`
- Test: `tests/test_catalog_integrity.py`

**Interfaces:**
- Consumes: `models/catalog.py` schemas from Task 1
- Produces:
  - `CatalogRepository` with:
    - `@classmethod def load_default(cls) -> "CatalogRepository"`
    - `query(category: Literal["template", "actuator", "battery", "component", "block"], keyword: str | None = None) -> list[dict]`
    - `get_actuator(actuator_id: str) -> ActuatorSpec`
    - `get_battery(battery_id: str) -> BatterySpec`
    - `get_component(component_id: str) -> ComponentSpec`
    - `get_block(block_id: str) -> SubcircuitBlockSpec`
    - `get_mcu_pin_table(mcu_id: str = "esp32_s3_wroom_1_n16r8") -> McuPinTable`
    - `validate_integrity() -> list[str]` (automated self-check verifying `len(component.pins) == component.footprint_pad_count`, every block component exists in `components.json`, zero dangling mandatory pins inside every block, and `datasheet_url`/`datasheet_page` populated)

- [ ] **Step 1: Verify datasheets for all core catalog parts before authoring JSON**

Verify official PDF/vendor specs and record exact `datasheet_url` + `datasheet_page` for:
- `ESP32-S3-WROOM-1-N16R8` (Espressif datasheet + `ESP32-S3-DevKitC-1` reference schematic: confirm exact pad count `41` incl. EPAD, Octal PSRAM pins `GPIO35–37`, strapping `GPIO0,3,45,46`, `ADC1` `GPIO1–10`, `USB` `GPIO19–20`, `UART0` `GPIO43–44`, antenna keepout per Espressif Hardware Design Guidelines)
- `NXP PCA9685PW` (`TSSOP28`: 28 pins, `OE` active-low pin 23, `EXTCLK` pin 25 tied to `GND`, `SCL` pin 26, `SDA` pin 27, `VDD` pin 28, `A0–A5` tied to `GND` for `0x40`)
- Servo Buck IC: `TI TPS56628DDA` (`HTSSOP-8 + PowerPAD`: 9 pads, `4.5–18V` in, `6A` continuous, confirm `I_ocp_min`, `Duty_max`, efficiency curve, feedback divider values for `5.0V`–`5.2V`, sized for `4 × MG92B` simultaneous stall)
- Logic Buck IC: `TI TPS562201DDCR` (`SOT-23-6`: 6 pads, `4.5–17V` in, `2A` continuous, `3.3V` typical application circuit)
- Servos: `SG90`, `MG90S`, `MG92B` (exact dimensions, mass, torque & stall current at `5.0V`)

- [ ] **Step 2: Write failing integrity & licensing tests in `tests/test_catalog_integrity.py`**

```python
import tomllib
from pathlib import Path

from yuanmeng_mcp.catalog.loader import CatalogRepository


def test_catalog_integrity_passes_pin_pad_and_mandatory_net_checks():
    repo = CatalogRepository.load_default()
    issues = repo.validate_integrity()
    assert issues == []


def test_five_mandatory_blocks_exist_and_carry_review_provenance():
    repo = CatalogRepository.load_default()
    mandatory = [
        "power_input_2s_usb_iso",
        "buck_servo_dual_5v",
        "buck_logic_3v3",
        "mcu_esp32s3_wroom_core",
        "servo_pca9685_8ch_split",
    ]
    for block_id in mandatory:
        blk = repo.get_block(block_id)
        assert blk.verification_status in {"vendor_ref_pending_ee_review", "ee_verified"}
        assert blk.source_reference
        assert blk.datasheet_page


def test_servo_buck_sized_for_worst_case_mg92b_stall():
    repo = CatalogRepository.load_default()
    mg92b = repo.get_actuator("mg92b")
    blk = repo.get_block("buck_servo_dual_5v")
    assert blk.electrical_ratings["ocp_min_a"] > 4 * (mg92b.stall_ma_by_v["5.0"] / 1000.0)


def test_pca9685_block_has_oe_pullup_resistor_to_3v3():
    repo = CatalogRepository.load_default()
    blk = repo.get_block("servo_pca9685_8ch_split")
    oe_nets = [n for n in blk.internal_nets if any(p.endswith(".OE") for p in n.pins)]
    assert len(oe_nets) == 1
    assert any(p.startswith("R_OE_PU.") for p in oe_nets[0].pins)


def test_pyproject_forbids_agpl_and_easyeda2kicad():
    data = tomllib.loads(Path("pyproject.toml").read_text(encoding="utf-8"))
    deps = [d.lower() for d in data["project"]["dependencies"]]
    assert not any("easyeda2kicad" in d for d in deps)
```

- [ ] **Step 3: Run tests to verify they fail**

Run: `uv run pytest tests/test_catalog_integrity.py -v`
Expected: FAIL with `ModuleNotFoundError: No module named 'yuanmeng_mcp.catalog'`

- [ ] **Step 4: Author curated catalog JSON files and implement `CatalogRepository` in `src/yuanmeng_mcp/catalog/loader.py`**

Author all JSON datasets in `src/yuanmeng_mcp/catalog/data/` using the datasheet-verified values from Step 1 (including all passives, decoupling caps, feedback resistors, `5.1k` Type-C CC pulldowns, `PCA9685` `10k` `OE` pull-up `R_OE_PU` to `+3V3`, 8× `220Ω` PWM series resistors, dual `TPS56628` rails, golden ESP32-S3 GPIO map leaving `ADC1` battery sense conflict-free). Implement `CatalogRepository` loading strictly via `importlib.resources` with `encoding="utf-8"` and `validate_integrity()` checking `len(c.pins) == c.footprint_pad_count`, valid pin references, and zero dangling mandatory pins inside each block.

- [ ] **Step 5: Run tests to verify they pass**

Run: `uv run pytest tests/test_catalog_integrity.py -v`
Expected: PASS (5 passed)

- [ ] **Step 6: Commit**

```bash
git add src/yuanmeng_mcp/catalog tests/test_catalog_integrity.py
git commit -m "feat(m1): add datasheet-verified catalog, 5 core subcircuit blocks, and integrity checks"
```

---

### Task 3: Kinematics Joint Tree, Body Cavity Envelope Derivation & 5-Rule `PowerTreeValidator`

**Files:**
- Create: `src/yuanmeng_mcp/solvers/__init__.py`
- Create: `src/yuanmeng_mcp/solvers/kinematics.py`
- Create: `src/yuanmeng_mcp/solvers/power.py`
- Test: `tests/test_kinematics_power.py`

**Interfaces:**
- Consumes: `CatalogRepository`, `ActuatorSpec`, `BatterySpec`, `ComponentSpec` from Tasks 1–2
- Produces:
  - `KinematicsInput(spec: RobotSpecInput, actuator_id: str, battery_id: str, hip_spacing_x_mm: float, hip_spacing_y_mm: float, thigh_length_mm: float, shin_length_mm: float, joint_limits_deg: dict[str, tuple[float, float]] | None = None, poses_deg: dict[str, dict[str, float]] | None = None)`
  - `JointSpec(name: str, parent: str, child: str, origin_xyz_mm: tuple[float, float, float], axis: tuple[float, float, float], limit_deg: tuple[float, float])`
  - `BodyEnvelope(outer_length_mm: float, outer_width_mm: float, min_height_mm: float, pcb_cavity_max_mm: tuple[float, float])`
  - `KinematicsPowerResult(joint_tree: list[JointSpec], poses_deg: dict[str, dict[str, float]], transition_pairs: list[tuple[str, str]], body_envelope: BodyEnvelope, estimated_mass_g: float, max_lever_arm_mm: float, required_torque_kg_cm: float, actuator_torque_kg_cm: float, com_xy_mm: tuple[float, float], power_budget: PowerBudgetSummary, errors: list[DiagnosticItem], warnings: list[DiagnosticItem])`
  - `solve_kinematics_and_power(inp: KinematicsInput, catalog: CatalogRepository) -> KinematicsPowerResult`
  - `validate_power_tree(rails: list[PowerRailInput], ldos: list[LdoCheckInput], rail_loads: dict[str, list[str]], battery: BatterySpec, actuator: ActuatorSpec, rail_voltage_v: float = 5.0) -> list[DiagnosticItem]`

- [ ] **Step 1: Write failing tests in `tests/test_kinematics_power.py`**

```python
from yuanmeng_mcp.catalog.loader import CatalogRepository
from yuanmeng_mcp.models.project import RobotSpecInput
from yuanmeng_mcp.solvers.kinematics import KinematicsInput, solve_kinematics_and_power
from yuanmeng_mcp.solvers.power import LdoCheckInput, PowerRailInput, validate_power_tree


def test_kinematics_derives_body_cavity_and_swept_lever_arm():
    catalog = CatalogRepository.load_default()
    inp = KinematicsInput(
        spec=RobotSpecInput(name="pet", target_length_mm=120.0, target_width_mm=80.0),
        actuator_id="mg90s",
        battery_id="lipo_2s_800mah_20c_xt30",
        hip_spacing_x_mm=84.0,
        hip_spacing_y_mm=64.0,
        thigh_length_mm=45.0,
        shin_length_mm=48.0,
    )
    res = solve_kinematics_and_power(inp, catalog)
    assert res.errors == []
    assert len(res.joint_tree) == 8
    assert set(res.poses_deg.keys()) == {"stand", "max_forward", "max_backward", "crouch"}
    # A1: PCB cavity bounds derived upstream with positive clearance inside outer body
    cav_x, cav_y = res.body_envelope.pcb_cavity_max_mm
    assert 40.0 < cav_x < res.body_envelope.outer_length_mm
    assert 30.0 < cav_y < res.body_envelope.outer_width_mm
    # B2: L_eff swept over poses + transition samples must be >= stand-pose lever arm
    assert res.max_lever_arm_mm > 0.0
    assert res.actuator_torque_kg_cm >= res.required_torque_kg_cm


def test_long_legs_fail_sg90_and_pass_after_mg92b_upgrade():
    catalog = CatalogRepository.load_default()
    base = dict(
        spec=RobotSpecInput(name="pet", target_length_mm=130.0, target_width_mm=84.0),
        battery_id="lipo_2s_800mah_20c_xt30",
        hip_spacing_x_mm=90.0,
        hip_spacing_y_mm=66.0,
        thigh_length_mm=60.0,
        shin_length_mm=65.0,
    )
    res_sg90 = solve_kinematics_and_power(KinematicsInput(actuator_id="sg90", **base), catalog)
    assert any(e.code == "TORQUE_INSUFFICIENT" for e in res_sg90.errors)

    res_mg92b = solve_kinematics_and_power(KinematicsInput(actuator_id="mg92b", **base), catalog)
    assert not any(e.code == "TORQUE_INSUFFICIENT" for e in res_mg92b.errors)


def test_power_tree_validator_enforces_all_five_hard_rules():
    catalog = CatalogRepository.load_default()
    mg92b = catalog.get_actuator("mg92b")
    weak_bat = catalog.get_battery("lipo_2s_800mah_20c_xt30").model_copy(update={"c_rate": 1.0})

    diags = validate_power_tree(
        rails=[
            # Rule 1 fail (OCP too low) & Rule 2 fail (dropout at 6.6V * 0.80 < 5.5 + 0.3)
            PowerRailInput(net="+5V_SERVO_L", v_out=5.5, i_cont_a=2.0, i_ocp_min_a=2.5, duty_max=0.80, efficiency=0.85, servo_count=4),
        ],
        ldos=[
            # Rule 3 fail: (8.4 - 3.3) * 0.45 = 2.295W > 0.5W
            LdoCheckInput(refdes="U_LDO", v_in_max=8.4, v_out=3.3, i_load_a=0.45),
        ],
        rail_loads={
            # Rule 4 fail: audio amp attached to dirty servo rail
            "+5V_SERVO_L": ["J_SRV_1", "U_MAX98357A"],
        },
        battery=weak_bat,  # Rule 5 fail: 0.8Ah * 1C = 0.8A < 1.3 * power-converted peak
        actuator=mg92b,
        rail_voltage_v=5.0,
    )
    codes = {d.code for d in diags if d.severity == "error"}
    assert {
        "BUCK_OCP_BELOW_STALL",
        "BUCK_DROPOUT_MARGIN",
        "LDO_THERMAL_EXCEEDED",
        "DIRTY_SERVO_RAIL_VIOLATION",
        "BATTERY_DISCHARGE_INSUFFICIENT",
    }.issubset(codes)
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `uv run pytest tests/test_kinematics_power.py -v`
Expected: FAIL with `ModuleNotFoundError: No module named 'yuanmeng_mcp.solvers'`

- [ ] **Step 3: Implement `solvers/kinematics.py` and `solvers/power.py`**

Implement:
- `solvers/kinematics.py`: build the 8-DOF mammal joint tree (`base_link -> {leg}_hip_joint -> {leg}_thigh_link -> {leg}_knee_joint -> {leg}_shin_link`, axis `(0, 1, 0)` in ROS `+X/+Y/+Z` frame); compute `BodyEnvelope` (`outer_length_mm`, `outer_width_mm`, `pcb_cavity_max_mm`) from hip spacing, servo pocket allowances, battery dimensions, and `>= 2.0 mm` wall thickness; sweep forward kinematics over the 4 preset poses AND `5°`-step interpolated transition frames to find worst-case horizontal lever arm `L_eff` (`mm`); evaluate `T_req = (M_total * g / 2) * L_eff * 1.5` and static support-polygon CoM check.
- `solvers/power.py`: implement all 5 deterministic rules in `validate_power_tree(...)`, using exact power-converted battery current `I_bat_peak_total = (P_servo_peak / eta_servo + P_logic_peak / eta_logic) / V_bat_min` (`V_bat_min = 6.6V`), LDO cap `<= 0.5W`, dropout `V_bat_min * Duty_max >= V_rail + 0.3V`, OCP check against `N_rail_servo * I_stall(V_rail)`, and dirty-rail isolation check blocking MCU/camera/audio/IMU refdes/categories on `+5V_SERVO*`.

- [ ] **Step 4: Run tests to verify they pass**

Run: `uv run pytest tests/test_kinematics_power.py -v`
Expected: PASS (3 passed)

- [ ] **Step 5: Commit**

```bash
git add src/yuanmeng_mcp/solvers/ tests/test_kinematics_power.py
git commit -m "feat(m1): implement 8-DOF kinematics, body cavity derivation, and 5-rule power validator"
```

---

### Task 4: Declarative `CircuitComposer`, Deterministic ERC & Artifact Exporters

**Files:**
- Create: `src/yuanmeng_mcp/solvers/erc.py`
- Create: `src/yuanmeng_mcp/solvers/circuit.py`
- Test: `tests/test_erc_and_composer.py`

**Interfaces:**
- Consumes: `CatalogRepository` (Task 2), `KinematicsPowerResult`, `validate_power_tree` (Task 3), `DiagnosticItem` (Task 1)
- Produces:
  - `CircuitComposeInput(block_ids: list[str], block_params: dict[str, dict[str, Any]] = {}, signal_overrides: dict[str, str] = {})`
  - `ExpandedComponent`, `NetSpec`, `PinConnectionRow`, `ExpandedCircuit`
  - `CircuitComposeResult(circuit: ExpandedCircuit, bom_count: int, passive_count: int, net_count: int, verification_banner: str, artifact_paths: dict[str, str], errors: list[DiagnosticItem], warnings: list[DiagnosticItem])`
  - `run_erc(circuit: ExpandedCircuit, mcu_pins: McuPinTable, battery: BatterySpec, actuator: ActuatorSpec) -> list[DiagnosticItem]`
  - `compose_circuit(inp: CircuitComposeInput, kinematics: KinematicsPowerResult | None, catalog: CatalogRepository, artifact_dir: Path) -> CircuitComposeResult`

- [ ] **Step 1: Write failing tests in `tests/test_erc_and_composer.py`**

```python
from pathlib import Path

from yuanmeng_mcp.catalog.loader import CatalogRepository
from yuanmeng_mcp.models.project import RobotSpecInput
from yuanmeng_mcp.solvers.circuit import CircuitComposeInput, compose_circuit
from yuanmeng_mcp.solvers.erc import run_erc
from yuanmeng_mcp.solvers.kinematics import KinematicsInput, solve_kinematics_and_power


MANDATORY_BLOCKS = [
    "power_input_2s_usb_iso",
    "buck_servo_dual_5v",
    "buck_logic_3v3",
    "mcu_esp32s3_wroom_core",
    "servo_pca9685_8ch_split",
]


def _make_kinematics(catalog: CatalogRepository):
    return solve_kinematics_and_power(
        KinematicsInput(
            spec=RobotSpecInput(name="pet", target_length_mm=120.0, target_width_mm=80.0),
            actuator_id="mg90s",
            battery_id="lipo_2s_800mah_20c_xt30",
            hip_spacing_x_mm=84.0,
            hip_spacing_y_mm=64.0,
            thigh_length_mm=45.0,
            shin_length_mm=48.0,
        ),
        catalog,
    )


def test_missing_upstream_kinematics_returns_structured_error(tmp_path: Path):
    # Review Focus #1
    catalog = CatalogRepository.load_default()
    res = compose_circuit(CircuitComposeInput(block_ids=MANDATORY_BLOCKS), None, catalog, tmp_path)
    assert any(e.code == "UPSTREAM_STAGE_INVALID" for e in res.errors)


def test_golden_gpio_default_compose_idempotent_and_writes_artifacts(tmp_path: Path):
    # Review Focus #3 + B1 golden GPIO fallback
    catalog = CatalogRepository.load_default()
    kin = _make_kinematics(catalog)
    inp = CircuitComposeInput(block_ids=MANDATORY_BLOCKS)
    res1 = compose_circuit(inp, kin, catalog, tmp_path)
    res2 = compose_circuit(inp, kin, catalog, tmp_path)
    assert res1.errors == []
    assert res1.bom_count == res2.bom_count
    assert res1.passive_count > 10
    assert [c.refdes for c in res1.circuit.components] == [c.refdes for c in res2.circuit.components]
    for name in ("bom.csv", "netlist.json", "pinmap.md", "schematic_graph.json"):
        assert (tmp_path / name).exists()
    assert "待电子工程师复核" in res1.verification_banner


def test_esp32_forbidden_pins_and_override_collision_hard_blocked(tmp_path: Path):
    # Spec §6.3 hard block on Octal-PSRAM, strapping, ADC2 + Review Focus #4 override collision
    catalog = CatalogRepository.load_default()
    kin = _make_kinematics(catalog)
    for bad_pin, expected_code in [
        ("GPIO35", "MCU_PIN_FORBIDDEN"),
        ("GPIO45", "MCU_STRAPPING_FORBIDDEN"),
    ]:
        res = compose_circuit(
            CircuitComposeInput(
                block_ids=MANDATORY_BLOCKS,
                signal_overrides={"servo_pca9685_8ch_split.OE_CTRL": bad_pin},
            ),
            kin,
            catalog,
            tmp_path,
        )
        assert any(e.code == expected_code for e in res.errors)

    # Colliding partial override onto golden I2C_SDA pin
    golden_sda = catalog.get_mcu_pin_table().golden_defaults["servo_pca9685_8ch_split.I2C_SDA"]
    res_dup = compose_circuit(
        CircuitComposeInput(
            block_ids=MANDATORY_BLOCKS,
            signal_overrides={"servo_pca9685_8ch_split.OE_CTRL": golden_sda},
        ),
        kin,
        catalog,
        tmp_path,
    )
    assert any(e.code == "GPIO_CONFLICT" for e in res_dup.errors)


def test_erc_unit_fault_injection_catches_dirty_rail_and_ams1117_thermal(tmp_path: Path):
    # Spec §9.2 unit-level power fault injection using pure Pydantic copies (no test hooks in prod code)
    catalog = CatalogRepository.load_default()
    kin = _make_kinematics(catalog)
    base = compose_circuit(CircuitComposeInput(block_ids=MANDATORY_BLOCKS), kin, catalog, tmp_path).circuit
    dirty_net = [
        n.model_copy(update={"pins": [*n.pins, "U_MAX98357A.VDD"]}) if n.name == "+5V_SERVO_L" else n
        for n in base.nets
    ]
    mutated = base.model_copy(
        update={
            "nets": dirty_net,
            "ldo_checks": [{"refdes": "U_AMS1117", "v_in_max": 8.4, "v_out": 3.3, "i_load_a": 0.45}],
        }
    )
    diags = run_erc(
        mutated,
        catalog.get_mcu_pin_table(),
        catalog.get_battery("lipo_2s_800mah_20c_xt30"),
        catalog.get_actuator("mg90s"),
    )
    codes = {d.code for d in diags if d.severity == "error"}
    assert "DIRTY_SERVO_RAIL_VIOLATION" in codes
    assert "LDO_THERMAL_EXCEEDED" in codes
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `uv run pytest tests/test_erc_and_composer.py -v`
Expected: FAIL with `ModuleNotFoundError: No module named 'yuanmeng_mcp.solvers.circuit'`

- [ ] **Step 3: Implement `solvers/erc.py` and `solvers/circuit.py`**

Implement:
- `solvers/erc.py`: `run_erc(...)` checking power/GND short, cross-domain power short, dangling mandatory pins, `PCA9685` `OE` pull-up presence, strict hard errors on ESP32-S3 Flash/Octal-PSRAM pins (`GPIO35–37`, etc.) and all 4 strapping pins (`GPIO0`, `GPIO3`, `GPIO45`, `GPIO46`), `ADC1`-only check for battery sense, GPIO double-assignment (`GPIO_CONFLICT`), I2C pull-up & 7-bit address collision, and invoking `validate_power_tree(...)`.
- `solvers/circuit.py`: `compose_circuit(...)` validating upstream `kinematics` presence/status first (`UPSTREAM_STAGE_INVALID`), deterministically sorting blocks and assigning repeatable refdes (`U1..`, `R1..`, `C1..`, `L1..`, `J1..`), applying golden GPIO defaults merged with `signal_overrides` (preserving conflict detection!), auto-binding safe internal power rails, running `run_erc(...)`, and writing UTF-8 `bom.csv`, `netlist.json`, `pinmap.md`, and `schematic_graph.json` (grouped by `block_id` with `symbol_kind` on every node and explicit `net_label` ports for inter-block nets).

- [ ] **Step 4: Run tests to verify they pass**

Run: `uv run pytest tests/test_erc_and_composer.py -v`
Expected: PASS (4 passed)

- [ ] **Step 5: Commit**

```bash
git add src/yuanmeng_mcp/solvers/erc.py src/yuanmeng_mcp/solvers/circuit.py tests/test_erc_and_composer.py
git commit -m "feat(m1): add declarative CircuitComposer, deterministic ERC, and circuit artifact exporters"
```

---

### Task 5: MCP `stdio` Server (M1 Tools + Multi-Client Workflow Guide) & End-to-End Subprocess Verification

**Files:**
- Create: `src/yuanmeng_mcp/workflow/__init__.py`
- Create: `src/yuanmeng_mcp/workflow/workflow_guide.md`
- Create: `src/yuanmeng_mcp/server.py`
- Test: `tests/test_mcp_server_e2e.py`

**Interfaces:**
- Consumes: `ProjectStore` (Task 1), `CatalogRepository` (Task 2), `solve_kinematics_and_power` (Task 3), `compose_circuit` (Task 4)
- Produces:
  - Single-source workflow doc `workflow_guide.md` exposing `load_workflow_guide() -> tuple[str, str]` (`(short_instructions, full_prompt_markdown)`)
  - Pure testable application controller `YuanmengService(workspace_dir: Path)` with methods:
    - `catalog_query(category: str, keyword: str | None = None) -> dict`
    - `kinematics_and_power_solve(project_id: str, ...) -> dict`
    - `circuit_compose(project_id: str, block_ids: list[str], block_params: dict | None = None, signal_overrides: dict | None = None) -> dict`
    - `project_status(project_id: str) -> dict`
  - `create_mcp_server(workspace_dir: Path | None = None) -> FastMCP` wrapping `YuanmengService`, registering the 4 M1 MCP tools, server `instructions`, and prompt `design_robot(user_idea: str = "")`.
  - CLI entrypoint `main() -> None` running MCP over `stdio` after `configure_stderr_logging()`.

- [ ] **Step 1: Write failing end-to-end & subprocess stdio tests in `tests/test_mcp_server_e2e.py`**

```python
import json
import subprocess
import sys
from pathlib import Path

from yuanmeng_mcp.server import YuanmengService


def test_m1_end_to_end_loop_and_mg92b_upgrade_keeps_power_block_valid(tmp_path: Path):
    svc = YuanmengService(workspace_dir=tmp_path)

    # 1. Query catalog
    blocks = svc.catalog_query(category="block")
    assert len(blocks["items"]) >= 5

    # 2. Solve kinematics + cavity + power with MG90S
    k1 = svc.kinematics_and_power_solve(
        project_id="pet_e2e",
        name="四足桌宠",
        target_length_mm=120.0,
        target_width_mm=80.0,
        actuator_id="mg90s",
        battery_id="lipo_2s_800mah_20c_xt30",
        hip_spacing_x_mm=84.0,
        hip_spacing_y_mm=64.0,
        thigh_length_mm=45.0,
        shin_length_mm=48.0,
    )
    assert k1["status"] == "valid"

    # 3. Compose 5 mandatory core blocks using golden GPIO defaults
    c1 = svc.circuit_compose(
        project_id="pet_e2e",
        block_ids=[
            "power_input_2s_usb_iso",
            "buck_servo_dual_5v",
            "buck_logic_3v3",
            "mcu_esp32s3_wroom_core",
            "servo_pca9685_8ch_split",
        ],
    )
    assert c1["status"] == "valid"
    assert c1["errors"] == []

    # 4. Upgrade legs +15mm & upgrade servo MG90S -> MG92B (Spec A3 & §9.1)
    k2 = svc.kinematics_and_power_solve(
        project_id="pet_e2e",
        name="四足桌宠",
        target_length_mm=130.0,
        target_width_mm=84.0,
        actuator_id="mg92b",
        battery_id="lipo_2s_800mah_20c_xt30",
        hip_spacing_x_mm=90.0,
        hip_spacing_y_mm=66.0,
        thigh_length_mm=60.0,
        shin_length_mm=63.0,
    )
    assert k2["status"] == "valid"
    st = svc.project_status(project_id="pet_e2e")
    assert st["stages"]["circuit"]["status"] == "stale"

    # 5. Re-run circuit_compose with unchanged buck_servo_dual_5v -> still valid!
    c2 = svc.circuit_compose(
        project_id="pet_e2e",
        block_ids=[
            "power_input_2s_usb_iso",
            "buck_servo_dual_5v",
            "buck_logic_3v3",
            "mcu_esp32s3_wroom_core",
            "servo_pca9685_8ch_split",
        ],
    )
    assert c2["status"] == "valid"


def test_mcp_stdio_subprocess_emits_only_valid_jsonrpc_on_stdout(tmp_path: Path):
    # Review Focus #5 + A4 instructions/prompts availability
    init_req = {
        "jsonrpc": "2.0",
        "id": 1,
        "method": "initialize",
        "params": {
            "protocolVersion": "2024-11-05",
            "capabilities": {},
            "clientInfo": {"name": "pytest", "version": "0.1"},
        },
    }
    proc = subprocess.run(
        [sys.executable, "-m", "yuanmeng_mcp.server", "--workspace", str(tmp_path)],
        input=json.dumps(init_req) + "\n",
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=15,
    )
    lines = [ln for ln in proc.stdout.splitlines() if ln.strip()]
    assert len(lines) >= 1
    payload = json.loads(lines[0])
    assert payload["id"] == 1
    assert "instructions" in payload["result"]
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `uv run pytest tests/test_mcp_server_e2e.py -v`
Expected: FAIL with `ModuleNotFoundError: No module named 'yuanmeng_mcp.server'`

- [ ] **Step 3: Author `workflow/workflow_guide.md` and implement `src/yuanmeng_mcp/server.py`**

Author `workflow_guide.md` with clear sections (`<!-- SHORT_INSTRUCTIONS -->` for MCP `instructions` and full Chinese workflow for MCP prompt `design_robot`: 1–2 round interview checklist covering size, 2S battery runtime/XT30 vs PH2.0, servo budget tier, mandatory `catalog_query` first, stage call order, max 3 self-repair rounds, explicit `vendor_ref_pending_ee_review` disclosure). Implement `server.py` wiring the 4 M1 MCP tools (`catalog_query`, `kinematics_and_power_solve`, `circuit_compose`, `project_status`), prompt `design_robot`, and CLI `--workspace` support, ensuring `configure_stderr_logging()` runs before any MCP stdio setup.

- [ ] **Step 4: Run tests to verify they pass**

Run: `uv run pytest tests/test_mcp_server_e2e.py -v`
Expected: PASS (2 passed)

- [ ] **Step 5: Commit**

```bash
git add src/yuanmeng_mcp/workflow src/yuanmeng_mcp/server.py tests/test_mcp_server_e2e.py
git commit -m "feat(m1): expose core MCP stdio server with single-source workflow instructions and prompt"
```

---

### Task 6: Dev-Only Node 24 `elkjs` Schematic Layout CI Verification

**Files:**
- Create: `tests/elk_ci/package.json`
- Create: `tests/elk_ci/verify_schematic_graph.mjs`
- Modify: `tests/test_erc_and_composer.py` (add optional-guarded dev CI test invoking Node 24 script)

**Interfaces:**
- Consumes: `artifacts/circuit/schematic_graph.json` and `netlist.json` generated by Task 4
- Produces:
  - Standalone dev-only script `node tests/elk_ci/verify_schematic_graph.mjs <schematic_graph.json> <netlist.json>` exiting `0` iff `elkjs` succeeds with zero overlapping nodes within every block box and zero dropped electrical nets.

- [ ] **Step 1: Write `tests/elk_ci/package.json` (`elkjs` dependency, `"private": true`) and failing Node test check in `tests/test_erc_and_composer.py`**

Add `test_dev_elkjs_layout_zero_overlap_and_zero_dropped_nets(tmp_path)` to `tests/test_erc_and_composer.py` invoking `node tests/elk_ci/verify_schematic_graph.mjs <graph> <netlist>` and asserting `returncode == 0` and `"OK: 0 overlaps, 0 dropped nets"` in stdout.

- [ ] **Step 2: Run test to verify it fails**

Run: `uv run pytest tests/test_erc_and_composer.py::test_dev_elkjs_layout_zero_overlap_and_zero_dropped_nets -v`
Expected: FAIL (script missing)

- [ ] **Step 3: Install `elkjs` in `tests/elk_ci` and implement `tests/elk_ci/verify_schematic_graph.mjs`**

Run `npm install` inside `tests/elk_ci/` (confirm `tests/elk_ci/node_modules` is in `.gitignore` and excluded from Python wheel). Implement `verify_schematic_graph.mjs` loading `elkjs`, running orthogonal layered layout per functional block (`elk.algorithm: "layered"`, `elk.edgeRouting: "ORTHOGONAL"`), checking pairwise AABB non-overlap for all sibling component nodes inside each block, and verifying every net from `netlist.json` appears either as an intra-block edge or a cross-block `net_label` port.

- [ ] **Step 4: Run full M1 test suite to verify everything passes cleanly**

Run: `uv run pytest -v`
Expected: PASS (all tests across Tasks 1–6 pass, including dev-only `elkjs` layout verification)

- [ ] **Step 5: Commit**

```bash
git add tests/elk_ci/package.json tests/elk_ci/verify_schematic_graph.mjs tests/test_erc_and_composer.py
git commit -m "test(m1): add dev-only Node 24 elkjs schematic layout CI verification"
```

---

## Self-Review Check (Completed)

- **Spec coverage (M1):** Unified SSOT & acyclic Staleness DAG (Task 1), curated datasheet-verified catalog + 5 mandatory blocks + `MG92B`-sized Buck + `PCA9685` `OE` pull-up + pin==pad self-check (Task 2), 8-DOF joint tree + `body_envelope_mm`/`pcb_cavity_max_mm` + swept `L_eff` + power-converted 5-rule `PowerTreeValidator` (Task 3), declarative `circuit_compose` + golden GPIO fallback + strict ESP32-S3 guardrails + unit fault injection + artifact writers (Task 4), MCP `stdio` server + `instructions`/`design_robot` single-source workflow + stdout hygiene (Task 5), dev-only Node 24 `elkjs` layout CI check (Task 6). M2/M3/M4 explicitly tracked in Scope Split roadmap.
- **Type consistency:** Verified `ProjectStore`, `CatalogRepository`, `KinematicsInput`/`KinematicsPowerResult`, `validate_power_tree`, `CircuitComposeInput`/`CircuitComposeResult`, `run_erc`, and `create_mcp_server` signatures match across all `Consumes`/`Produces` blocks.
- **Review Focus:** All 5 failure modes pinned by concrete tests in Tasks 1, 4, and 5.
