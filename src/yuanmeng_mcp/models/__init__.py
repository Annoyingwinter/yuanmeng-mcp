"""Pydantic models for hardware catalogs and unified project state."""

from yuanmeng_mcp.models.catalog import (
    ActuatorSpec,
    BatterySpec,
    BlockComponentInstance,
    BlockExternalPort,
    BlockInternalNet,
    ComponentSpec,
    McuPinRule,
    McuPinTable,
    PinSpec,
    SubcircuitBlockSpec,
    SymbolKind,
    VerificationStatus,
)
from yuanmeng_mcp.models.project import (
    STAGE_DEPENDENCY_GRAPH,
    DiagnosticItem,
    ProjectState,
    RobotSpecInput,
    StageEnvelope,
    StageName,
    StageStatus,
)

__all__ = [
    "ActuatorSpec",
    "BatterySpec",
    "BlockComponentInstance",
    "BlockExternalPort",
    "BlockInternalNet",
    "ComponentSpec",
    "DiagnosticItem",
    "McuPinRule",
    "McuPinTable",
    "PinSpec",
    "ProjectState",
    "RobotSpecInput",
    "STAGE_DEPENDENCY_GRAPH",
    "StageEnvelope",
    "StageName",
    "StageStatus",
    "SubcircuitBlockSpec",
    "SymbolKind",
    "VerificationStatus",
]
