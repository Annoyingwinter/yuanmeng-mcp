"""Single-source workflow guide loader shared across MCP instructions, prompts, and skills."""

from __future__ import annotations

import re
from importlib import resources

_START_MARKER = "<!-- SHORT_INSTRUCTIONS_START -->"
_END_MARKER = "<!-- SHORT_INSTRUCTIONS_END -->"
_MARKER_RE = re.compile(
    rf"{re.escape(_START_MARKER)}\s*(.*?)\s*{re.escape(_END_MARKER)}",
    re.DOTALL,
)


def load_workflow_guide() -> tuple[str, str]:
    """Load ``workflow_guide.md`` via ``importlib.resources`` using UTF-8.

    Returns ``(short_instructions, full_prompt_markdown)``.
    """
    raw = (
        resources.files("yuanmeng_mcp.workflow")
        .joinpath("workflow_guide.md")
        .read_text(encoding="utf-8")
    )
    match = _MARKER_RE.search(raw)
    if match is None:
        raise ValueError(
            "workflow_guide.md is missing SHORT_INSTRUCTIONS_START / SHORT_INSTRUCTIONS_END markers"
        )
    short_instructions = match.group(1).strip()
    if not short_instructions:
        raise ValueError("workflow_guide.md short instructions section is empty")

    full_prompt_markdown = (
        raw.replace(_START_MARKER, "").replace(_END_MARKER, "").strip()
    )
    return short_instructions, full_prompt_markdown
