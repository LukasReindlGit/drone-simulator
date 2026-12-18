# Drone Simulator

Design small drones, RC planes and hybrids, fly them virtually with a real open-source flight controller, and only then 3D print them.

**Status:** early development. You can fly the example X-wing tailsitter on a little map in the browser, with the keyboard or a gamepad, controlled by real ArduPilot firmware (see [Fly it](#fly-it)). There is no builder UI yet.

## Fly it

Only Docker is needed. One command builds everything, starts ArduPilot SITL and the simulator, and prints the URL:

```bash
scripts/fly.sh                 # then open http://127.0.0.1:8765/
scripts/fly.sh --port 9000     # another port
```

The first start compiles ArduPilot into a Docker image, which takes 10 to 20 minutes; later starts take about a minute. The page is served on `127.0.0.1` only. `Ctrl-C` stops everything.

**On a server.** The page is not reachable from the network. Forward the port over SSH from your own computer, then open `http://127.0.0.1:8765/` there:

```bash
ssh -N -L 8765:127.0.0.1:8765 you@example.com
```

**Flying.** The keys are shown on the page:

| Key | What it does |
|---|---|
| `Enter` / `Backspace` | arm / disarm |
| `W` / `S` | throttle up / down; it stays where you leave it |
| `Space` | throttle to the centre line: hold the height |
| `A` / `D` | yaw left / right |
| `↑` / `↓` | pitch forward / back |
| `←` / `→` | roll left / right |
| `1` / `2` / `3` | flight mode QHOVER / QLOITER (holds its position) / QLAND (lands by itself) |
| `C` | camera: chase, pilot on the ground, from above |
| `R` | reset: back on the pad with a fresh flight controller (also after a crash) |

A first flight: wait until the hint at the bottom says *Ready* (the flight controller needs its GPS fix, which the simulator fast-forwards), press `Enter`, hold `W` until the aircraft climbs, then `Space` to hold the height. Press `2` for QLOITER and use the arrows to fly around. To land, ease the throttle a little below the centre line with `S`, or press `3`. Touching down faster than 1.5 m/s counts as a crash; `R` puts you back on the pad.

A gamepad works too (it takes over when it is plugged in); the page shows its buttons next to the keys.

## The idea in one minute

1. Build an aircraft in the browser from a parametric skeleton and real parts (motors, props, batteries, electronics).
2. Shape its skin in Blender, and sync it back.
3. Fly it with a gamepad, controlled by real ArduPilot firmware running in SITL.
4. Export skin, skeleton and mounting positions for printing.

The first aircraft is an **X-wing tailsitter**: four props, takes off like a quadcopter, tips over and cruises on its wings (similar in shape to the Helsing HX-2).

## Development

Only Docker is required: Node.js and pnpm run in a pinned container. Packages live in `packages/`.

```bash
scripts/check.sh                    # install, lint, typecheck, all tests (what CI runs)
scripts/check.sh packages/physics   # the same, but only the tests matching a selector
scripts/node.sh pnpm format         # format all files with Biome
scripts/node.sh pnpm <command>      # any other pnpm command
scripts/sitl-smoke.sh               # build the pinned ArduPlane SITL image and smoke-test it (CI job)
scripts/sitl-hover.sh               # closed-loop hover of the X-wing tailsitter on real SITL (CI job)
scripts/sitl-session.sh             # the session on real SITL, SITL killed mid-flight (CI job)
scripts/fly-e2e.sh                  # fly.sh flown with key events in a headless browser (CI job)
scripts/sitl.sh start --params FILE # run SITL with the JSON backend; see docker/sitl/README.md
```

The first SITL image build compiles ArduPilot and takes 10 to 20 minutes; later runs use Docker's cache.

## Documentation

- [Vision and scope](docs/01-vision.md)
- [The aircraft model: skeleton, skin, parts](docs/02-aircraft-model.md)
- [Simulation concept](docs/03-simulation.md)
- [Roadmap and the vertical slice](docs/04-roadmap.md)
- [Decision log](docs/05-decisions.md)
- [Open questions](docs/06-open-questions.md)
- [Software architecture](docs/07-architecture.md)
- [Aerodynamics and mass properties](docs/08-aerodynamics-and-mass.md)
- [Art direction](docs/09-art-direction.md)
