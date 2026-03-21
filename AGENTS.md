# h_cyclometer AGENTS

These instructions apply to this repository.

## Language

- Use Chinese for user-facing communication by default.

## Session Memory

- Read `WORKLOG.md` first at session start.
- Use `WORKLOG.md` as the canonical project handover memory.
- After each major milestone, update `WORKLOG.md` with:
  - Confirmed facts
  - Current blocker
  - Next concrete steps
- Keep historical timeline entries; do not remove prior records unless explicitly requested.

## Architecture Guardrails

- Keep layering clear: `main -> apps -> bsp`.
- Keep `bsp` structure constrained to:
  - `bsp/devices`
  - `bsp/drivers`
  - `bsp/include`
- Keep `bsp/drivers` C-style abstract interfaces.
- Keep `apps` in C++ with private implementation details hidden (PImpl where appropriate).
- Prefer SDK configuration for log-level control instead of temporary source edits.
