# ArduPlane SITL image

Unmodified ArduPilot ArduPlane, built for the SITL board, flown by our physics through ArduPilot's
JSON backend (`--model JSON:<address>`). How the link works: [architecture, section 4](../../docs/07-architecture.md#4-the-flight-loop).

## Pinned release: Plane-4.7.3

| | |
|---|---|
| Tag | `Plane-4.7.3` |
| Commit | `d9c5097c3d8333435712ffed86bca8ce00c4bb46` |
| Base image | `ubuntu:22.04`, pinned by digest in the `Dockerfile` |
| Image tag | `drone-sim-sitl:plane-4.7.3` (derived from the `Dockerfile`, see `scripts/sitl.sh image`) |

Why this one:

- It is ArduPilot's current stable Plane release: on 2026-12-17 the upstream tag `ArduPlane-stable`
  points at the same commit. No `Plane-4.8` release exists yet.
- A release tag, not `master`: parameter names and behaviour stay fixed until we move on purpose
  (architecture, section 12).
- A patch release of its series, so it carries the fixes found after `4.7.0`.
- It has what milestone 1 needs: QuadPlane with copter tailsitters (`Q_TAILSIT_ENABLE`), and the
  JSON backend with quaternion attitude and `rc` input. Both were read in this release's source.

The `Dockerfile` checks that the tag still resolves to the pinned commit, so a moved tag fails the
build instead of silently changing the firmware. To upgrade: change `ARDUPILOT_TAG` and
`ARDUPILOT_COMMIT` together, run `scripts/sitl-smoke.sh` and the closed-loop tests, and note the
release in the issue.

Only the submodules the SITL build needs are fetched (waf, MAVLink, DroneCAN, littlefs, lwip). The build
uses at most two compile jobs and takes roughly 10 to 20 minutes on four cores; later builds come
from Docker's layer cache.

## Usage

```bash
scripts/sitl.sh build                                    # build the image
scripts/sitl.sh start --params my.parm --fdm-address IP  # start, returns once params are loaded
scripts/sitl.sh logs                                     # SITL console output
scripts/sitl.sh stop                                     # SIGTERM, waits until the container is gone
scripts/sitl-smoke.sh                                    # build + start + smoke test + stop
scripts/sitl-hover.sh                                    # build + start + closed-loop hover + stop
scripts/sitl-session.sh                                  # build + start + session, kill SITL mid-flight
```

`scripts/sitl-session.sh` starts SITL the same way, flies the session (`packages/host/src/session-sitl.test.ts`)
up to a hover, and kills the container with `docker kill` once the test writes a marker file. The
test expects the session to end in `failed(sitl_exited)`.

`scripts/sitl-hover.sh` starts SITL with `params/copter-tailsitter.parm` and `--speedup 100`, then flies
the example long-body double-X tailsitter, compiled from `examples/x-tail-tailsitter/aircraft.yaml`, in free-run
(`packages/host/src/hover-sitl.test.ts`). The parameter file is what the `ardupilot-copter-tailsitter`
firmware profile writes for that aircraft; a unit test fails if the two differ. Without a large `--speedup`, SITL paces itself to real time even in lockstep.

`start` always runs SITL with:

- `--model JSON:<fdm-address>`: SITL sends servo packets to `<fdm-address>:9002/udp` and expects the
  JSON reply on the same socket. The address must be a dotted IPv4 address; SITL does not resolve
  host names. Default `127.0.0.1`: the physics shares the container's network namespace
  (`docker run --network container:<name>`).
- `--defaults /params/defaults.parm`: the given parameter file, mounted read-only. SITL stops if it
  cannot load it.
- `--wipe` and a fresh tmpfs as working directory: the EEPROM (`eeprom.bin`) starts empty every time.
- `--serial0 tcp:0`: MAVLink on TCP 5760 inside the container without waiting for a client. SITL's
  default for SERIAL0 is `tcp:0:wait`, which blocks start-up until a ground station connects.
  `--mavlink-port P` publishes it on `127.0.0.1:P`.
- `-I0`, `--speedup 1` (changeable with `--speedup`).

The container runs as a non-root user on a read-only root file system, with `--init` so that
`docker stop` (SIGTERM) ends SITL at once (measured: under 0.2 s, exit code 143, also while SITL
waits for a physics reply), and is limited to 1 CPU and 512 MB.

`--params` takes any ArduPilot parameter file. The upstream default files are inside the image at
`/opt/ardupilot/default_params/` (for example `quadplane-copter_tailsitter.parm`).
