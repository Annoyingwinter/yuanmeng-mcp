"""Atomic UTF-8 project store with acyclic staleness propagation."""

from __future__ import annotations

import hashlib
import json
import os
import re
import tempfile
from collections import deque
from pathlib import Path
from typing import Any

from pydantic import BaseModel

from yuanmeng_mcp.models.project import (
    STAGE_DEPENDENCY_GRAPH,
    DiagnosticItem,
    ProjectState,
    StageName,
)

_PROJECT_ID_RE = re.compile(r"\A[A-Za-z0-9][A-Za-z0-9_-]{0,63}\Z")
_WINDOWS_RESERVED_NAMES = frozenset(
    {
        "CON",
        "PRN",
        "AUX",
        "NUL",
        *(f"COM{i}" for i in range(1, 10)),
        *(f"LPT{i}" for i in range(1, 10)),
    }
)


def _to_jsonable(value: Any) -> Any:
    """Recursively convert BaseModel and container values into JSON-safe types."""
    if isinstance(value, BaseModel):
        return value.model_dump(mode="json")
    if isinstance(value, dict):
        return {str(k): _to_jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_to_jsonable(item) for item in value]
    return value


class ProjectStore:
    """Persistent UTF-8 store for ``ProjectState`` documents."""

    def __init__(self, base_dir: Path) -> None:
        self.base_dir = Path(base_dir)

    def validate_project_id(self, project_id: str) -> str:
        """Validate ``project_id`` against traversal and Windows reserved names."""
        if not isinstance(project_id, str) or not _PROJECT_ID_RE.fullmatch(project_id):
            raise ValueError(f"Invalid project_id: {project_id!r}")
        if project_id.upper() in _WINDOWS_RESERVED_NAMES:
            raise ValueError(f"Invalid project_id: {project_id!r}")
        return project_id

    def project_dir(self, project_id: str) -> Path:
        """Return the validated directory path for a project."""
        valid_id = self.validate_project_id(project_id)
        return self.base_dir / valid_id

    def _project_file(self, project_id: str) -> Path:
        return self.project_dir(project_id) / "project.json"

    def _write_state_atomic(self, state: ProjectState) -> None:
        pdir = self.project_dir(state.project_id)
        pdir.mkdir(parents=True, exist_ok=True)
        target = pdir / "project.json"
        payload = json.dumps(
            state.model_dump(mode="json"),
            ensure_ascii=False,
            indent=2,
        )

        tmp_path: Path | None = None
        try:
            with tempfile.NamedTemporaryFile(
                mode="w",
                encoding="utf-8",
                dir=pdir,
                prefix=".project_",
                suffix=".tmp",
                delete=False,
            ) as tmp_file:
                tmp_path = Path(tmp_file.name)
                tmp_file.write(payload)
                tmp_file.flush()
                os.fsync(tmp_file.fileno())
            os.replace(tmp_path, target)
        except Exception:
            if tmp_path is not None and tmp_path.exists():
                tmp_path.unlink(missing_ok=True)
            raise

    def load_or_create(self, project_id: str) -> ProjectState:
        """Load an existing ``project.json`` or initialize a new project state."""
        valid_id = self.validate_project_id(project_id)
        project_file = self._project_file(valid_id)
        if project_file.exists():
            raw = project_file.read_text(encoding="utf-8")
            return ProjectState.model_validate_json(raw)
        state = ProjectState(project_id=valid_id)
        self._write_state_atomic(state)
        return state

    def compute_digest(self, payload: Any) -> str:
        """Compute canonical sorted-JSON SHA-256 digest for any payload."""
        canonical = json.dumps(
            _to_jsonable(payload),
            sort_keys=True,
            ensure_ascii=False,
            separators=(",", ":"),
        )
        return hashlib.sha256(canonical.encode("utf-8")).hexdigest()

    def save_stage(
        self,
        state: ProjectState,
        stage: StageName,
        data: BaseModel | dict[str, Any] | None,
        input_digest: str,
        errors: list[DiagnosticItem],
        warnings: list[DiagnosticItem],
    ) -> list[StageName]:
        """Persist a stage update and mark populated downstream stages stale."""
        self.validate_project_id(state.project_id)
        envelope = state.stages[stage]
        envelope.revision += 1
        envelope.input_digest = input_digest
        envelope.data = data.model_dump(mode="json") if isinstance(data, BaseModel) else data
        envelope.errors = list(errors)
        envelope.warnings = list(warnings)
        envelope.status = (
            "failed" if any(item.severity == "error" for item in errors) else "valid"
        )

        staled: list[StageName] = []
        visited: set[StageName] = {stage}
        queue: deque[StageName] = deque(STAGE_DEPENDENCY_GRAPH[stage])
        while queue:
            downstream = queue.popleft()
            if downstream in visited:
                continue
            visited.add(downstream)
            downstream_env = state.stages[downstream]
            if downstream_env.status != "empty":
                downstream_env.status = "stale"
                staled.append(downstream)
            for next_stage in STAGE_DEPENDENCY_GRAPH[downstream]:
                if next_stage not in visited:
                    queue.append(next_stage)

        self._write_state_atomic(state)
        return staled
