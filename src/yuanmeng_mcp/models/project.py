"""Unified project SSOT models and acyclic stage dependency graph."""

from __future__ import annotations

from typing import Any, Generic, Literal, TypeVar, get_args

from pydantic import BaseModel, Field, model_validator

StageName = Literal[
    "spec",
    "kinematics_power",
    "circuit",
    "pcb_form",
    "mech_assembly",
    "preview_export",
]

StageStatus = Literal["empty", "valid", "failed", "stale"]

T = TypeVar("T")

_ALL_STAGE_NAMES: tuple[StageName, ...] = get_args(StageName)


class DiagnosticItem(BaseModel):
    """Structured error or warning reported by a pipeline stage."""

    code: str
    severity: Literal["error", "warning"]
    message: str
    field: str | None = None
    suggestion: str | None = None


class RobotSpecInput(BaseModel):
    """Top-level user design specification for a 4-legged desktop pet."""

    name: str
    target_length_mm: float = Field(gt=0, allow_inf_nan=False)
    target_width_mm: float = Field(gt=0, allow_inf_nan=False)
    budget_cny: float | None = Field(default=None, gt=0, allow_inf_nan=False)
    optional_features: list[str] = Field(default_factory=list)


class StageEnvelope(BaseModel, Generic[T]):
    """Versioned envelope storing a single stage's state and diagnostics."""

    revision: int = 0
    input_digest: str = ""
    status: StageStatus = "empty"
    data: T | None = None
    errors: list[DiagnosticItem] = Field(default_factory=list)
    warnings: list[DiagnosticItem] = Field(default_factory=list)


def _default_stages() -> dict[StageName, StageEnvelope[Any]]:
    return {stage: StageEnvelope() for stage in _ALL_STAGE_NAMES}


class ProjectState(BaseModel):
    """Unified single-source-of-truth project document."""

    project_id: str
    stages: dict[StageName, StageEnvelope[Any]] = Field(default_factory=_default_stages)

    @model_validator(mode="after")
    def _ensure_all_stages_present(self) -> ProjectState:
        for stage in _ALL_STAGE_NAMES:
            if stage not in self.stages:
                self.stages[stage] = StageEnvelope()
        return self


STAGE_DEPENDENCY_GRAPH: dict[StageName, tuple[StageName, ...]] = {
    "spec": ("kinematics_power",),
    "kinematics_power": ("circuit", "mech_assembly"),
    "circuit": ("pcb_form",),
    "pcb_form": ("mech_assembly",),
    "mech_assembly": ("preview_export",),
    "preview_export": (),
}
