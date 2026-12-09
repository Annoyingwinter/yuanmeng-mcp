"""MCP stdio server and application service for yuanmeng-mcp (M1 + M2 tools)."""

from __future__ import annotations

import argparse
import functools
import json
import os
import shutil
import tempfile
from pathlib import Path
from typing import Any

import anyio.to_thread
from pydantic import ValidationError

try:
    from mcp.server.mcpserver import MCPServer
except ImportError:  # pragma: no cover - fallback for mcp<2
    from mcp.server.fastmcp import FastMCP as MCPServer  # type: ignore[import-not-found,no-redef]

from yuanmeng_mcp.catalog.loader import CatalogRepository
from yuanmeng_mcp.exporters.kicad_pcb import export_kicad_pcb
from yuanmeng_mcp.exporters.pcb_3d import export_pcb_3d  # build123d is imported lazily inside
from yuanmeng_mcp.logging_config import configure_stderr_logging
from yuanmeng_mcp.models.project import DiagnosticItem, RobotSpecInput
from yuanmeng_mcp.solvers.circuit import CircuitComposeInput, compose_circuit
from yuanmeng_mcp.solvers.erc import ExpandedCircuit
from yuanmeng_mcp.solvers.kinematics import (
    KinematicsInput,
    KinematicsPowerResult,
    solve_kinematics_and_power,
)
from yuanmeng_mcp.solvers.pcb_form import (
    KICAD_PCB_DISCLAIMER,
    PcbFormInput,
    PcbFormResult,
    _banner as _pcb_verification_banner,
    solve_pcb_form,
)
from yuanmeng_mcp.store import ProjectStore
from yuanmeng_mcp.workflow import load_workflow_guide


def _dump_diags(items: list[DiagnosticItem]) -> list[dict[str, Any]]:
    return [item.model_dump(mode="json") for item in items]


def _invalid_project_id_diag(exc: ValueError) -> dict[str, Any]:
    return DiagnosticItem(
        code="INVALID_PROJECT_ID",
        severity="error",
        field="project_id",
        message=str(exc),
        suggestion=(
            "Use 1-64 ASCII alphanumeric, '_' or '-' characters, "
            "starting with alphanumeric."
        ),
    ).model_dump(mode="json")


def _validation_error_diags(exc: ValidationError) -> list[dict[str, Any]]:
    diags: list[dict[str, Any]] = []
    for err in exc.errors():
        loc = ".".join(str(part) for part in err.get("loc", ())) or None
        diags.append(
            DiagnosticItem(
                code="INVALID_INPUT",
                severity="error",
                field=loc,
                message=str(err.get("msg", "Invalid input")),
                suggestion="Check parameter types and values against the tool schema.",
            ).model_dump(mode="json")
        )
    if not diags:
        diags.append(
            DiagnosticItem(
                code="INVALID_INPUT",
                severity="error",
                message=str(exc),
                suggestion="Check parameter types and values against the tool schema.",
            ).model_dump(mode="json")
        )
    return diags


def _kinematics_error_response(
    project_id: str,
    errors: list[dict[str, Any]],
    *,
    revision: int = 0,
    staled_downstream: list[str] | None = None,
) -> dict[str, Any]:
    return {
        "project_id": project_id,
        "status": "failed",
        "revision": revision,
        "staled_downstream": list(staled_downstream or []),
        "body_envelope": None,
        "estimated_mass_g": None,
        "max_lever_arm_mm": None,
        "required_torque_kg_cm": None,
        "actuator_torque_kg_cm": None,
        "power_budget": None,
        "errors": errors,
        "warnings": [],
    }


def _circuit_error_response(
    project_id: str,
    errors: list[dict[str, Any]],
    *,
    revision: int = 0,
    staled_downstream: list[str] | None = None,
) -> dict[str, Any]:
    return {
        "project_id": project_id,
        "status": "failed",
        "revision": revision,
        "staled_downstream": list(staled_downstream or []),
        "bom_count": 0,
        "passive_count": 0,
        "net_count": 0,
        "verification_banner": "",
        "artifact_paths": {},
        "errors": errors,
        "warnings": [],
    }


def _pcb_form_response(
    project_id: str,
    *,
    status: str,
    revision: int,
    staled_downstream: list[str],
    board_mm: list[float] | None,
    target_layers: int | None,
    placement_count: int,
    mating_keepouts: list[dict[str, Any]],
    power_corridors: list[dict[str, Any]],
    pca9685_rotation_deg: float | None,
    courtyard_area_ratio: float | None,
    artifact_paths: dict[str, str],
    verification_banner: str,
    errors: list[dict[str, Any]],
    warnings: list[dict[str, Any]],
) -> dict[str, Any]:
    return {
        "project_id": project_id,
        "status": status,
        "revision": revision,
        "staled_downstream": list(staled_downstream),
        "board_mm": board_mm,
        "target_layers": target_layers,
        "placement_count": placement_count,
        "mating_keepouts": mating_keepouts,
        "power_corridors": power_corridors,
        "pca9685_rotation_deg": pca9685_rotation_deg,
        "courtyard_area_ratio": courtyard_area_ratio,
        "artifact_paths": artifact_paths,
        "kicad_pcb_disclaimer": KICAD_PCB_DISCLAIMER,
        "verification_banner": verification_banner,
        "errors": errors,
        "warnings": warnings,
    }


def _pcb_form_error_response(
    project_id: str,
    errors: list[dict[str, Any]],
    verification_banner: str,
    *,
    revision: int = 0,
) -> dict[str, Any]:
    return _pcb_form_response(
        project_id,
        status="failed",
        revision=revision,
        staled_downstream=[],
        board_mm=None,
        target_layers=None,
        placement_count=0,
        mating_keepouts=[],
        power_corridors=[],
        pca9685_rotation_deg=None,
        courtyard_area_ratio=None,
        artifact_paths={},
        verification_banner=verification_banner,
        errors=errors,
        warnings=[],
    )


PCB_ARTIFACT_NAMES = ("pcb_layout.json", "board.kicad_pcb", "pcb_assembly.step", "pcb_assembly.glb")


def _write_pcb_artifacts(
    result: PcbFormResult,
    circuit: ExpandedCircuit,
    catalog: CatalogRepository,
    artifacts_root: Path,
    dest_dir: Path,
) -> dict[str, str]:
    """Write all four pcb_form artifacts atomically as a set.

    Every file is first written into a staging directory inside ``artifacts_root``; only when all
    four succeeded are they moved into ``dest_dir`` with ``os.replace``. Existing files are moved
    aside first and restored if any replace fails, so a failure leaves the previous set untouched.
    The staging and backup directories are always removed. Raises on any failure.
    """
    artifacts_root.mkdir(parents=True, exist_ok=True)
    stage = Path(tempfile.mkdtemp(prefix=".pcb_staging_", dir=artifacts_root))
    try:
        (stage / "pcb_layout.json").write_text(
            json.dumps(result.model_dump(mode="json"), ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
        export_kicad_pcb(result, circuit, catalog, stage / "board.kicad_pcb")
        export_pcb_3d(result, stage)
        for name in PCB_ARTIFACT_NAMES:
            path = stage / name
            if not path.is_file() or path.stat().st_size == 0:
                raise RuntimeError(f"{name} is missing or empty after export")

        dest_dir.mkdir(parents=True, exist_ok=True)
        backup = stage / ".previous"
        backup.mkdir()
        moved_aside: list[str] = []
        placed: list[str] = []
        try:
            for name in PCB_ARTIFACT_NAMES:
                if (dest_dir / name).exists():
                    os.replace(dest_dir / name, backup / name)
                    moved_aside.append(name)
            for name in PCB_ARTIFACT_NAMES:
                os.replace(stage / name, dest_dir / name)
                placed.append(name)
        except BaseException:
            for name in placed:
                (dest_dir / name).unlink(missing_ok=True)
            for name in moved_aside:
                os.replace(backup / name, dest_dir / name)
            raise
    finally:
        shutil.rmtree(stage, ignore_errors=True)
    return {name: str(dest_dir / name) for name in PCB_ARTIFACT_NAMES}


class YuanmengService:
    """Pure, testable M1 application service orchestrating catalog, store, and solvers."""

    def __init__(self, workspace_dir: Path) -> None:
        self.workspace_dir = Path(workspace_dir)
        self.store = ProjectStore(self.workspace_dir / "projects")
        self.catalog = CatalogRepository.load_default()

    def catalog_query(
        self,
        category: str,
        keyword: str | None = None,
    ) -> dict[str, Any]:
        """Query bundled hardware catalog entries by category and optional keyword."""
        try:
            items = self.catalog.query(category, keyword)  # type: ignore[arg-type]
        except ValueError as exc:
            err = DiagnosticItem(
                code="INVALID_CATALOG_CATEGORY",
                severity="error",
                field="category",
                message=str(exc),
                suggestion=(
                    "Valid categories are: 'template', 'actuator', "
                    "'battery', 'component', 'block'."
                ),
            )
            return {
                "category": category,
                "count": 0,
                "items": [],
                "errors": [err.model_dump(mode="json")],
            }
        return {
            "category": category,
            "count": len(items),
            "items": items,
        }

    def kinematics_and_power_solve(
        self,
        project_id: str,
        name: str,
        target_length_mm: float,
        target_width_mm: float,
        actuator_id: str,
        battery_id: str,
        hip_spacing_x_mm: float,
        hip_spacing_y_mm: float,
        thigh_length_mm: float,
        shin_length_mm: float,
        budget_cny: float | None = None,
        optional_features: list[str] | None = None,
        joint_limits_deg: dict[str, tuple[float, float]] | None = None,
        poses_deg: dict[str, dict[str, float]] | None = None,
    ) -> dict[str, Any]:
        """Persist spec, solve 8-DOF kinematics and 5-rule power budget, and save stage."""
        try:
            valid_id = self.store.validate_project_id(project_id)
        except ValueError as exc:
            return _kinematics_error_response(project_id, [_invalid_project_id_diag(exc)])

        try:
            spec = RobotSpecInput(
                name=name,
                target_length_mm=target_length_mm,
                target_width_mm=target_width_mm,
                budget_cny=budget_cny,
                optional_features=optional_features if optional_features is not None else [],
            )
            kin_input = KinematicsInput(
                spec=spec,
                actuator_id=actuator_id,
                battery_id=battery_id,
                hip_spacing_x_mm=hip_spacing_x_mm,
                hip_spacing_y_mm=hip_spacing_y_mm,
                thigh_length_mm=thigh_length_mm,
                shin_length_mm=shin_length_mm,
                joint_limits_deg=joint_limits_deg,
                poses_deg=poses_deg,
            )
        except ValidationError as exc:
            return _kinematics_error_response(valid_id, _validation_error_diags(exc))

        state = self.store.load_or_create(valid_id)
        spec_digest = self.store.compute_digest(spec)
        staled_from_spec = self.store.save_stage(
            state, "spec", spec, spec_digest, [], []
        )
        kin_digest = self.store.compute_digest(kin_input)

        try:
            result = solve_kinematics_and_power(kin_input, self.catalog)
        except KeyError as exc:
            msg = exc.args[0] if exc.args else str(exc)
            err = DiagnosticItem(
                code="UNKNOWN_CATALOG_ITEM",
                severity="error",
                field="battery_id" if "battery_id" in msg else "actuator_id",
                message=msg,
                suggestion="Run catalog_query(category='actuator') and catalog_query(category='battery') first.",
            )
            staled_from_kin = self.store.save_stage(
                state, "kinematics_power", None, kin_digest, [err], []
            )
            staled = [
                s
                for s in dict.fromkeys([*staled_from_spec, *staled_from_kin])
                if s != "kinematics_power"
            ]
            env = state.stages["kinematics_power"]
            return _kinematics_error_response(
                valid_id,
                [err.model_dump(mode="json")],
                revision=env.revision,
                staled_downstream=staled,
            )

        staled_from_kin = self.store.save_stage(
            state,
            "kinematics_power",
            result,
            kin_digest,
            result.errors,
            result.warnings,
        )
        staled = [
            s
            for s in dict.fromkeys([*staled_from_spec, *staled_from_kin])
            if s != "kinematics_power"
        ]
        env = state.stages["kinematics_power"]

        return {
            "project_id": valid_id,
            "status": env.status,
            "revision": env.revision,
            "staled_downstream": staled,
            "body_envelope": result.body_envelope.model_dump(mode="json"),
            "estimated_mass_g": result.estimated_mass_g,
            "max_lever_arm_mm": result.max_lever_arm_mm,
            "required_torque_kg_cm": result.required_torque_kg_cm,
            "actuator_torque_kg_cm": result.actuator_torque_kg_cm,
            "power_budget": result.power_budget.model_dump(mode="json"),
            "errors": _dump_diags(result.errors),
            "warnings": _dump_diags(result.warnings),
        }

    def circuit_compose(
        self,
        project_id: str,
        block_ids: list[str],
        block_params: dict[str, dict[str, Any]] | None = None,
        signal_overrides: dict[str, str] | None = None,
    ) -> dict[str, Any]:
        """Compose declarative subcircuit blocks, run ERC, export UTF-8 artifacts, and save stage."""
        try:
            valid_id = self.store.validate_project_id(project_id)
        except ValueError as exc:
            return _circuit_error_response(project_id, [_invalid_project_id_diag(exc)])

        try:
            inp = CircuitComposeInput(
                block_ids=block_ids,
                block_params=block_params if block_params is not None else {},
                signal_overrides=signal_overrides if signal_overrides is not None else {},
            )
        except ValidationError as exc:
            return _circuit_error_response(valid_id, _validation_error_diags(exc))

        state = self.store.load_or_create(valid_id)
        kin_env = state.stages["kinematics_power"]
        kinematics: KinematicsPowerResult | None = None
        if kin_env.status == "valid" and kin_env.data is not None:
            kinematics = KinematicsPowerResult.model_validate(kin_env.data)

        artifact_dir = self.store.project_dir(valid_id) / "artifacts" / "circuit"
        result = compose_circuit(inp, kinematics, self.catalog, artifact_dir)

        circuit_digest = self.store.compute_digest(
            {"input": inp, "kinematics_digest": kin_env.input_digest}
        )
        staled = self.store.save_stage(
            state,
            "circuit",
            result,
            circuit_digest,
            result.errors,
            result.warnings,
        )
        env = state.stages["circuit"]

        return {
            "project_id": valid_id,
            "status": env.status,
            "revision": env.revision,
            "staled_downstream": staled,
            "bom_count": result.bom_count,
            "passive_count": result.passive_count,
            "net_count": result.net_count,
            "verification_banner": result.verification_banner,
            "artifact_paths": result.artifact_paths,
            "errors": _dump_diags(result.errors),
            "warnings": _dump_diags(result.warnings),
        }

    def pcb_form_solve(
        self,
        project_id: str,
        board_length_mm: float | None = None,
        board_width_mm: float | None = None,
        corner_radius_mm: float = 3.0,
        mounting_hole_dia_mm: float = 2.7,
        target_layers: int = 2,
        edge_assignments: dict[str, str] | None = None,
    ) -> dict[str, Any]:
        """Solve the PCB form from valid kinematics + circuit, export layout/KiCad/STEP/GLB, save stage."""
        try:
            valid_id = self.store.validate_project_id(project_id)
        except ValueError as exc:
            return _pcb_form_error_response(
                project_id,
                [_invalid_project_id_diag(exc)],
                _pcb_verification_banner(None, self.catalog),
            )

        try:
            inp = PcbFormInput(
                board_length_mm=board_length_mm,
                board_width_mm=board_width_mm,
                corner_radius_mm=corner_radius_mm,
                mounting_hole_dia_mm=mounting_hole_dia_mm,
                target_layers=target_layers,  # type: ignore[arg-type]
                edge_assignments=edge_assignments if edge_assignments is not None else {},
            )
        except ValidationError as exc:
            return _pcb_form_error_response(
                valid_id,
                _validation_error_diags(exc),
                _pcb_verification_banner(None, self.catalog),
            )

        state = self.store.load_or_create(valid_id)
        kin_env = state.stages["kinematics_power"]
        kinematics: KinematicsPowerResult | None = None
        if kin_env.status == "valid" and kin_env.data is not None:
            kinematics = KinematicsPowerResult.model_validate(kin_env.data)
        circuit_env = state.stages["circuit"]
        circuit: ExpandedCircuit | None = None
        if circuit_env.data is not None and circuit_env.data.get("circuit") is not None:
            circuit = ExpandedCircuit.model_validate(circuit_env.data["circuit"])

        result = solve_pcb_form(
            inp,
            kinematics,
            circuit,
            self.catalog,
            circuit_stage_status=circuit_env.status,
        )
        pcb_env = state.stages["pcb_form"]
        if any(e.code == "UPSTREAM_STAGE_INVALID" for e in result.errors):
            # Never overwrite (or bump) the pcb_form stage from a stale/missing upstream.
            return _pcb_form_error_response(
                valid_id,
                _dump_diags(result.errors),
                result.verification_banner,
                revision=pcb_env.revision,
            )

        artifact_paths: dict[str, str] = {}
        if not any(e.severity == "error" for e in result.errors):
            assert circuit is not None  # guaranteed: no UPSTREAM_STAGE_INVALID
            artifacts_root = self.store.project_dir(valid_id) / "artifacts"
            try:
                artifact_paths = _write_pcb_artifacts(
                    result, circuit, self.catalog, artifacts_root, artifacts_root / "pcb"
                )
            except Exception as exc:  # noqa: BLE001 - any exporter/OS failure becomes a diagnostic
                result.errors.append(
                    DiagnosticItem(
                        code="EXPORT_FAILED",
                        severity="error",
                        field="artifact_paths",
                        message=f"PCB artifact export failed: {type(exc).__name__}: {exc}",
                        suggestion=(
                            "Close any program holding files in artifacts/pcb (e.g. a STEP/GLB "
                            "viewer), check free disk space and permissions, then re-run "
                            "pcb_form_solve. Previously exported artifacts were left untouched."
                        ),
                    )
                )

        digest = self.store.compute_digest(
            {"input": inp, "circuit_digest": circuit_env.input_digest}
        )
        staled = self.store.save_stage(
            state, "pcb_form", result, digest, result.errors, result.warnings
        )
        return _pcb_form_response(
            valid_id,
            status=pcb_env.status,
            revision=pcb_env.revision,
            staled_downstream=staled,
            board_mm=[
                result.board_length_mm,
                result.board_width_mm,
                result.board_thickness_mm,
            ],
            target_layers=result.target_layers,
            placement_count=len(result.placements),
            mating_keepouts=[k.model_dump(mode="json") for k in result.mating_keepouts],
            power_corridors=[c.model_dump(mode="json") for c in result.power_corridors],
            pca9685_rotation_deg=result.pca9685_rotation_deg,
            courtyard_area_ratio=result.courtyard_area_ratio,
            artifact_paths=artifact_paths,
            verification_banner=result.verification_banner,
            errors=_dump_diags(result.errors),
            warnings=_dump_diags(result.warnings),
        )

    def project_status(self, project_id: str) -> dict[str, Any]:
        """Return a compact stage status, staleness, and open-error snapshot for a project."""
        try:
            valid_id = self.store.validate_project_id(project_id)
        except ValueError as exc:
            return {
                "project_id": project_id,
                "stages": {},
                "stale_stages": [],
                "open_errors": [_invalid_project_id_diag(exc)],
            }

        state = self.store.load_or_create(valid_id)
        stages_summary = {
            stage: {
                "status": env.status,
                "revision": env.revision,
                "error_count": len(env.errors),
                "warning_count": len(env.warnings),
            }
            for stage, env in state.stages.items()
        }
        stale_stages = [
            stage for stage, env in state.stages.items() if env.status == "stale"
        ]
        open_errors = [
            {"stage": stage, **err.model_dump(mode="json")}
            for stage, env in state.stages.items()
            for err in env.errors
        ]
        return {
            "project_id": state.project_id,
            "stages": stages_summary,
            "stale_stages": stale_stages,
            "open_errors": open_errors,
        }


def create_mcp_server(workspace_dir: Path | None = None) -> MCPServer:
    """Build the MCP server with single-source instructions, 5 tools, and design_robot prompt."""
    short_instructions, full_guide = load_workflow_guide()
    mcp = MCPServer(name="yuanmeng-mcp", instructions=short_instructions)
    service = YuanmengService(workspace_dir or Path.cwd())

    @mcp.tool(
        name="catalog_query",
        description=(
            "Query datasheet-verified hardware catalog entries "
            "(categories: template, actuator, battery, component, block)."
        ),
    )
    def catalog_query(
        category: str,
        keyword: str | None = None,
    ) -> dict[str, Any]:
        return service.catalog_query(category=category, keyword=keyword)

    @mcp.tool(
        name="kinematics_and_power_solve",
        description=(
            "Validate 8-DOF quadruped kinematics, derive body/PCB cavity envelope, "
            "check swept torque margin, and validate the 5-rule power tree."
        ),
    )
    def kinematics_and_power_solve(
        project_id: str,
        name: str,
        target_length_mm: float,
        target_width_mm: float,
        actuator_id: str,
        battery_id: str,
        hip_spacing_x_mm: float,
        hip_spacing_y_mm: float,
        thigh_length_mm: float,
        shin_length_mm: float,
        budget_cny: float | None = None,
        optional_features: list[str] | None = None,
        joint_limits_deg: dict[str, tuple[float, float]] | None = None,
        poses_deg: dict[str, dict[str, float]] | None = None,
    ) -> dict[str, Any]:
        return service.kinematics_and_power_solve(
            project_id=project_id,
            name=name,
            target_length_mm=target_length_mm,
            target_width_mm=target_width_mm,
            actuator_id=actuator_id,
            battery_id=battery_id,
            hip_spacing_x_mm=hip_spacing_x_mm,
            hip_spacing_y_mm=hip_spacing_y_mm,
            thigh_length_mm=thigh_length_mm,
            shin_length_mm=shin_length_mm,
            budget_cny=budget_cny,
            optional_features=optional_features,
            joint_limits_deg=joint_limits_deg,
            poses_deg=poses_deg,
        )

    @mcp.tool(
        name="circuit_compose",
        description=(
            "Compose declarative subcircuit blocks into an expanded netlist, run ERC, "
            "and export UTF-8 BOM, netlist, pinmap, and schematic graph artifacts."
        ),
    )
    def circuit_compose(
        project_id: str,
        block_ids: list[str],
        block_params: dict[str, dict[str, Any]] | None = None,
        signal_overrides: dict[str, str] | None = None,
    ) -> dict[str, Any]:
        return service.circuit_compose(
            project_id=project_id,
            block_ids=block_ids,
            block_params=block_params,
            signal_overrides=signal_overrides,
        )

    @mcp.tool(
        name="pcb_form_solve",
        description=(
            "Solve the main PCB form inside the body cavity (outline, 4 mounting holes, "
            "semantic edge placement, mating keepouts, 4mm servo power corridors, PCA9685 "
            "orientation, density) and export pcb_layout.json, board.kicad_pcb (no schematic "
            "back-annotation), pcb_assembly.step and pcb_assembly.glb. Requires valid "
            "kinematics_power and circuit stages."
        ),
    )
    async def pcb_form_solve(
        project_id: str,
        board_length_mm: float | None = None,
        board_width_mm: float | None = None,
        corner_radius_mm: float = 3.0,
        mounting_hole_dia_mm: float = 2.7,
        target_layers: int = 2,
        edge_assignments: dict[str, str] | None = None,
    ) -> dict[str, Any]:
        # The CAD export can take seconds (first build123d import); keep the event loop free.
        return await anyio.to_thread.run_sync(
            functools.partial(
                service.pcb_form_solve,
                project_id=project_id,
                board_length_mm=board_length_mm,
                board_width_mm=board_width_mm,
                corner_radius_mm=corner_radius_mm,
                mounting_hole_dia_mm=mounting_hole_dia_mm,
                target_layers=target_layers,
                edge_assignments=edge_assignments,
            )
        )

    @mcp.tool(
        name="project_status",
        description=(
            "Inspect stage statuses, revision counts, stale downstream stages, "
            "and open diagnostics for a project."
        ),
    )
    def project_status(project_id: str) -> dict[str, Any]:
        return service.project_status(project_id=project_id)

    @mcp.prompt(
        name="design_robot",
        description="圆梦 4 足 8-DOF 桌面机器狗机电协同设计完整工作流指南。",
    )
    def design_robot(user_idea: str = "") -> str:
        idea = user_idea.strip()
        if idea:
            return f"{full_guide}\n\n---\n\n## 用户初始需求\n{idea}"
        return full_guide

    return mcp


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="yuanmeng-mcp",
        description="Run the yuanmeng-mcp stdio MCP server.",
    )
    parser.add_argument(
        "--workspace",
        type=Path,
        default=Path.cwd(),
        help="Workspace directory containing the projects/ state folder (defaults to cwd).",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> None:
    """Entry point for the stdio MCP server (configures stderr logging first)."""
    logger = configure_stderr_logging()
    args = _parse_args(argv)
    workspace_dir = args.workspace.resolve()
    logger.info("Starting yuanmeng-mcp stdio server (workspace=%s)", workspace_dir)
    server = create_mcp_server(workspace_dir=workspace_dir)
    server.run(transport="stdio")


if __name__ == "__main__":
    main()
