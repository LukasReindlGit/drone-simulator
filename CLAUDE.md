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
5. Every force in the simulation comes from a named equation with a source cited in the code. No
   made-up tuning factors (a necessary approximation is named and documented as one). Each equation
   gets a unit test against a hand calculation.
6. If an issue's "Depends on" issues are not merged into `ai/develop`, finish as blocked.

## This machine

- No Node or pnpm on the host: run them in Docker (pinned `node` image). `scripts/check.sh` must work
  with only Docker installed. Do not install system packages.
- Shared server with other running apps, 4 cores, about 4 GB free RAM. Compile with at most 2 jobs.
  Never stop, restart or prune containers, images or volumes that this project did not create.
  Prefix your own containers with `drone-sim-` and publish ports on `127.0.0.1` only.
- GitHub Actions cannot run until the human pushes: "green in CI" criteria are verified locally with
  the same commands, and the issue comment says that CI itself has not run yet.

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
CI also runs `scripts/aero-bake.sh` (the quick aero bake of the example with real XFOIL and AVL,
`docker/aero`); run it too when a change touches `packages/bake` or `docker/aero`. It builds the image
only if `drone-sim-aero:xfoil6.99-avl3.52` is missing; a change to `docker/aero` must change that tag.
CI also runs `scripts/sitl-smoke.sh` (real ArduPlane SITL in Docker, `docker/sitl`); run it too when a
change touches the SITL image, `scripts/sitl*.sh` or the firmware link. CI then runs
`scripts/sitl-hover.sh` (closed-loop hover of the example tailsitter); run it too when a change touches
the firmware profile, physics, sensors, the flight loop or the hover test. CI then runs
`scripts/sitl-transition.sh` (hover, tip over, 20 s level plane flight, tip back, land); run it too
when a change touches the firmware profile, physics, aerodynamics, the example aircraft or the
transition test. The parameter file is written for the example compiled with its aero bake. CI also runs `scripts/web-e2e.sh` (the web app in a headless Chromium, docker/browser); run it too
when a change touches `packages/web`, `packages/protocol` or the gateway. CI also runs `scripts/sitl-gamepad.sh` (mocked gamepad in the web app on SITL, with link loss); run it
too when a change touches the pilot input in `packages/web`, the gateway's pilot handling or the
profile's `rc`/failsafe parameters. CI then runs
`scripts/sitl-session.sh` (the session on SITL, with SITL killed mid-flight); run it too when a change
touches the session (`packages/host/src/session*.ts`, `sitl-launcher.ts`) or the MAVLink client. CI last
runs `scripts/fly-e2e.sh` (`scripts/fly.sh` flown with key events in a headless browser) and
`scripts/fly-e2e.sh --remote` (the same behind the login of remote mode); run them too when a change
touches `scripts/fly.sh`, the fly host (`packages/host/src/fly*.ts`, `external-sitl.ts`), the flight
page in `packages/web`, or remote mode (`auth.ts`, the gateway's login handling).

## Git rules (enforced by `.claude/hooks/guard_git.py`)

Work on `ai/<n>-<slug>` branches from `ai/develop`; merge back with `--no-ff` when the
check is green. Never commit to or merge into `main`, `master`, `develop`, never rebase `ai/develop`,
**never push** (the human does). Details: `docs/GIT_WORKFLOW.md`.
<!-- AI-github-setup:end -->
