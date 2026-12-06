# yuanmeng-mcp

MCP server for 4-legged servo desktop pet electro-mechanical design.

## Quickstart (`uv` / `uvx`)

Requires Python `>= 3.11` and [`uv`](https://docs.astral.sh/uv/). Zero KiCad, zero Java, and zero AGPL-3.0 dependencies are required.

```bash
uv sync --dev
uv run pytest
```

Or run the MCP server via `uvx` / `uv run`:

```bash
uv run yuanmeng-mcp
```

## Important Notes

- **Future CAD Dependencies (`build123d` / `OCP`)**: Later mechanical geometry milestones introduce `build123d` and `OCP` (OpenCASCADE), whose initial wheel download can be large (several hundred MB).
- **`.kicad_pcb` One-Way Export**: Any `.kicad_pcb` artifacts produced by downstream stages are one-way exports; manual edits made in KiCad are not back-annotated into the project SSOT (`project.json`).
- **Electrical Subcircuit Verification Disclaimer**: Built-in subcircuit blocks default to `verification_status = "vendor_ref_pending_ee_review"`. Treat reference designs as unverified vendor drafts until an electrical engineer completes review and signs off.
