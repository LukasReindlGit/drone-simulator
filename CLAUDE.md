# drone-simulator: CLAUDE.md

Browser-based flight simulator for 3D-printable drones and RC planes, flown by ArduPilot SITL.
Read `docs/07-architecture.md` (modules, contracts, stack) and `docs/08-aerodynamics-and-mass.md`
(bake pipeline) before implementing. Milestone 1 is the vertical slice in `docs/04-roadmap.md`.

## Hard rules

1. Public repo: no personal details, hostnames, domains or secrets in code, docs or issues.
2. Module boundaries from the architecture doc hold: firmware specifics only in the firmware
   package; `physics`, `sensors`, `design` do no I/O. If a boundary must change, update the doc
   in the same change and say so on the issue.
3. SI units, NED/FRD inside the simulation. Always quaternions towards ArduPilot, never Euler.
4. Never claim something was verified against SITL, Blender or a solver unless it really ran.
5. If an issue's "Depends on" issues are not merged into `ai/develop`, finish as blocked.

<!-- AI-github-setup:start (managed by bootstrap.py; edit outside the markers) -->
## Working on issues (AI-github-setup)

- Work is tracked **only in GitHub issues**; the pinned backlog **#1** is the priority list
  (its order *is* the priority; `Now` before `Next`). New work → new issue from the template
  (Goal / Acceptance criteria / Verification), a `P0`–`P3` label, and a line in the backlog.
- **`/next [n]`** works the next eligible issue end to end (`.claude/skills/next/SKILL.md`).
  **`/logs`** reports on unattended batch runs.
- **Never implement `needs-decision` issues**; they wait on a human decision.
- Labels: `ai-in-progress` (claimed by a session), `ai-merged` (merged into `ai/develop`, waiting
  for the human's push), `rework` (+ a human comment: send the result back; worked before everything
  else), `model:sonnet|opus` (model the batch runner uses), `on-hold`, `tracking` (epic).
- **Unattended:** `scripts/batch.py` runs `/next` repeatedly, one fresh session per issue
  (`--dry-run` first; stop with `touch .batch/STOP`). Usage: `docs/ai/README.md`.
- Settings of this workflow (branches, check command, triage): `.claude/workflow.json`.

## Check command

`scripts/check.sh` is what CI runs. Run it before every merge; never weaken a test to get green.

## Git rules (enforced by `.claude/hooks/guard_git.py`)

Work on `ai/<n>-<slug>` branches from `ai/develop`; merge back with `--no-ff` when the
check is green. Never commit to or merge into `main`, `master`, `develop`, never rebase `ai/develop`,
**never push** (the human does). Details: `docs/GIT_WORKFLOW.md`.
<!-- AI-github-setup:end -->
