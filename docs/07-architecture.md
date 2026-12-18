# Software architecture

Status: proposal, 2026-12-17, amended the same day for [precalculated aerodynamics and mass properties](08-aerodynamics-and-mass.md). Builds on [the decision log](05-decisions.md) and treats it as settled. It does **not** adopt the roadmap's milestones 2-5, the physics stages in [the simulation concept](03-simulation.md), or "differential thrust vs elevons". The design leaves room for all of them without depending on any.

The owner asked for two things: **robust** and **modular**, so that functions can be added later. In this document:

- *Robust* means a failure in one part is detected, named and contained. The firmware's own failsafes do their job, and every run can be reproduced in a test.
- *Modular* means each future feature touches a small set of modules that can be named in advance. Section 10 checks that against five concrete additions.

## 1. Summary of positions

| Topic | Position |
|---|---|
| Processes | Browser app, **sim host** (Node.js), ArduPilot SITL (Docker), Blender addon. Physics and SITL always run on the same machine. |
| Language | TypeScript for everything except the Blender addon (Python). One aircraft and mass-properties implementation is shared by browser and host. |
| Clock | **The physics owns simulation time.** SITL runs in lockstep and follows the physics timestamp. The sim host decides real-time vs. as-fast-as-possible. |
| Firmware link | ArduPilot's JSON SITL interface over UDP, behind a `FirmwareLink` interface. Nothing JSON-specific leaks out of it. |
| Pilot input | Gamepad → browser → WebSocket → sim host → `rc` field of the JSON reply → ArduPilot. The physics never sees sticks. |
| Browser transport | One WebSocket with versioned JSON messages. The host also serves the web app. |
| Frames and units | SI units and NED/FRD inside the simulation, matching ArduPilot, so that boundary needs no conversion. glTF conventions for meshes. Two explicit conversion functions, both tested. |
| Aircraft file | A directory: `aircraft.yaml` (versioned, migrated on load) plus glTF meshes. The skeleton is stored as template parameters. |
| Blender sync | Through files, no socket. The host writes reference geometry; the addon writes the skin back; the host watches the file. |
| Key seam | `SimModel`: a flat, numeric description compiled from the aircraft file. Physics only ever sees this. |

## 2. System overview

```mermaid
flowchart LR
  subgraph Browser["Browser"]
    UI["builder UI"]
    VIEW["3D view (Three.js)"]
    PAD["gamepad (Gamepad API)"]
    DESIGNb["design (shared TS)"]
  end
  subgraph Host["Simulation host (one machine)"]
    GW["gateway: HTTP + WebSocket"]
    SES["session: lifecycle, pacing, recorder"]
    DESIGNh["design (shared TS)"]
    PHY["physics + sensors"]
    LINK["firmware link: ArduPilot JSON"]
    MAV["MAVLink client"]
    FILES["aircraft store + file watcher"]
  end
  SITL["ArduPilot SITL (ArduPlane, Docker)"]
  BL["Blender + addon"]
  DIR[("aircraft directory")]

  UI --- DESIGNb
  PAD -- "pilot input" --> GW
  GW -- "state, events" --> VIEW
  GW <--> SES
  SES --> PHY
  SES <--> LINK
  LINK <-->|"UDP 9002: PWM / sensor JSON"| SITL
  MAV <-->|"MAVLink TCP"| SITL
  SES --- MAV
  SES --- DESIGNh
  FILES <--> DIR
  BL <--> DIR
  SES --- FILES
```

- **Browser.** Builder, 3D view, flight view and gamepad. It computes CG and mass live using the shared `design` package, so dragging the battery needs no round trip. It never runs the flight loop: a background tab gets its timers throttled, and a browser cannot speak UDP.
- **Sim host.** One Node.js process. It runs the flight loop, supervises SITL, stores aircraft files, serves the web app and the WebSocket.
- **SITL.** Unmodified ArduPlane in a Docker container, started and stopped by the host. It is co-located with the physics because lockstep runs at hundreds of round trips per second over UDP. Only the WebSocket is allowed to cross a network.
- **Blender.** Outside the loop. It talks to the rest only through files in the aircraft directory.

This partly answers [open question 4](06-open-questions.md): the host plus SITL run as one unit, locally in Docker for milestone 1. A remote host also works, because only the WebSocket crosses the network. Over a network the pilot feels one network round trip of latency on top of the local loop.

## 3. Modules and their contracts

| Module | Runs in | Responsibility | Must not know about |
|---|---|---|---|
| `aircraft` | browser, host | schema, load, validate, migrate, save | physics, firmware |
| `catalog` | browser, host | parts data (YAML files in the repo) and lookup | everything else |
| `design` | browser, host | expand skeleton template; mass, CG and inertia; compile `SimModel`; design warnings | firmware, transport |
| `physics` | host | rigid body, force sources, ground contact, battery; produces truth state | file format, firmware, wall clock |
| `sensors` | host | truth state → `SensorFrame` (IMU, position, velocity, battery) | firmware protocol |
| `firmware/ardupilot` | host | `FirmwareProfile` (params, output map, RC map) and `FirmwareLink` (JSON/UDP, lockstep) | aircraft file, browser |
| `session` | host | state machine, pacing, SITL process, recorder, crash events | rendering |
| `gateway` | host | WebSocket protocol, static files, file watcher events; in remote mode the login, session cookies and one pilot at a time, the newest login taking over from an older one (`auth.ts`, #28, #32) | physics internals |
| `protocol` | browser, host | WebSocket message types plus version | — |
| `web` | browser | builder, viewer, flight HUD, gamepad mapping | firmware |
| `bake` | host (solvers in Docker) | background jobs: skin + print settings → structure mass properties; geometry → aero coefficient tables. See [08](08-aerodynamics-and-mass.md) | firmware, flight loop |
| `blender-addon` | Blender | load reference, export skin | the aircraft schema (it only sees glTF and a small manifest) |

Dependencies point one way: `aircraft` ← `design` ← `physics` ← `sensors` ← `firmware` ← `session` ← `gateway`. `catalog` and `protocol` are leaves. Physics, sensors and design do no I/O. That one rule makes most of the testing in section 9 possible.

`bake` depends on `design` (the `Skeleton` it turns into aero geometry) and on nothing downstream of it; it does file I/O (the `baked/` cache) and, through its solvers, runs processes (XFOIL and AVL, which `scripts/aero-bake.sh` provides in the `docker/aero` image). Since [#14](https://github.com/LukasReindlGit/drone-simulator/issues/14), see [08](08-aerodynamics-and-mass.md), "Quick bake".

Since [#15](https://github.com/LukasReindlGit/drone-simulator/issues/15) the table format (`AeroTables`, `AeroGrid`, `AeroReference`, `checkTables`) lives in `design` (`aero-tables.ts`), because the `SimModel` carries the tables to the physics and `physics` must not depend on `bake`; `bake` re-exports it unchanged. `host` now depends on `bake` too (`aero-bake.ts`: which baked tables fit the aircraft, by input hash). The arrows are otherwise unchanged: `bake` ← `host`, never `bake` ← `physics`.

`firmware` depends on `physics` and `sensors` for types only: `ActuatorCommands` (physics) is what a frame carries, `SensorFrame` (sensors) is what a reply is built from. Neither knows about firmware. ([#4](https://github.com/LukasReindlGit/drone-simulator/issues/4) made this explicit; before, the line read `physics / firmware` side by side.)

Since [#36](https://github.com/LukasReindlGit/drone-simulator/issues/36) `firmware-ardupilot` also depends on `design` directly, for the stall speed of the aero tables (`stallSpeedMps`, `design/src/aero-analysis.ts`), from which the profile derives the fixed-wing parameters. It already reached `design`'s types through `physics`; the arrow points the same way as before (`design` ← `firmware`), so nothing upstream learns about firmware. The profile's `params(model)` now depends on `SimModel.aero`: the checked-in `docker/sitl/params/copter-tailsitter.parm` is written for the example compiled with its bake (see [08](08-aerodynamics-and-mass.md), "Plane flight").

### The contracts that matter

Sketches, not final code:

```ts
// design → physics. Physics knows nothing else about an aircraft.
interface SimModel {
  massKg: number;
  cgBody: Vec3;                 // m, FRD body frame, from the design origin
  inertiaBody: Mat3;            // kg·m², about the CG
  rotors: Rotor[];              // position, thrust axis, spin direction, thrust/torque curves, actuatorId
  aero: AeroTables;             // baked coefficients over alpha, beta, airspeed
  contacts: ContactPoint[];     // kind: "gear" | "structure"
  battery: BatteryModel;
}

type ActuatorId = string;                       // "motor1", later "elevon_left", ...
type ActuatorCommands = Record<ActuatorId, number>; // motors 0..1, servos -1..1

interface Physics {                             // deterministic: no I/O, no wall clock
  reset(initial: TruthState): void;
  step(dt: number, cmd: ActuatorCommands, env: Environment): TruthState;
}

// Firmware side: one implementation per firmware, plus a fake for tests.
interface FirmwareLink {
  nextFrame(): Promise<FirmwareFrame | LinkEvent>;   // outputs + frame counter, or reset/timeout
  reply(sensors: SensorFrame, rc: RcChannels): void;
}
interface FirmwareProfile {
  params(a: ResolvedAircraft): ParamSet;             // complete parameter file for this aircraft
  outputs(a: ResolvedAircraft): OutputMap;           // channel → actuatorId + scaling
  rc(p: PilotInput): RcChannels;                     // sticks and buttons → RC PWM, incl. failsafe
}

interface PilotSource { latest(simTime: number): PilotInput }  // gamepad over WebSocket, or a script
```

As built in [#4](https://github.com/LukasReindlGit/drone-simulator/issues/4) (`packages/firmware-ardupilot/src/link.ts`): `nextFrame()` returns a `FirmwareFrame` (`frameCount`, `frameRateHz`, `dtS`, `missedFrames`, `actuators` already mapped through the profile's `OutputMap`, and `raw` PWM for the recorder only) or a `LinkEvent` (`reset`, `timeout`). `reply()` throws `NonFiniteValueError` instead of sending a non-finite value. `ArduPilotJsonLink` and `FakeFirmware` both implement it and both enforce one reply per frame. `SensorFrame` lives in the `sensors` package.

As built in [#5](https://github.com/LukasReindlGit/drone-simulator/issues/5): `SimModel` and its parts (`Rotor`, `ContactPoint`, `BatteryModel`, `Curve`) are types in `packages/design/src/sim-model.ts`, together with `Vec3`, `Mat3` and `ActuatorId`; `physics` imports them as types only and re-exports `Vec3`, so the arrow `design ← physics` holds. Rotors carry measured static thrust, torque and current curves over the command; `aero` joined with [#15](https://github.com/LukasReindlGit/drone-simulator/issues/15) (below). The implementation is `RigidBodyPhysics` (`packages/physics/src/rigid-body.ts`): `reset(initial, env)` takes a partial `InitialState` and returns the `TruthState` there, because the initial acceleration needs the environment; `step` checks every force source for non-finite output and throws `PhysicsInvalidError` naming the source. `TruthState` holds the CG's position, velocity and kinematic acceleration (NED), the attitude quaternion, the body rates and the battery. The ground is the plane NED down = 0, so the world origin sits on the ground below the spawn point. `toSensorFrame(truth, env)` in `sensors` turns a truth state into a `SensorFrame` with ideal sensors at the CG.

As built in [#6](https://github.com/LukasReindlGit/drone-simulator/issues/6):

- `FirmwareProfile` (`packages/firmware-ardupilot/src/copter-tailsitter.ts`) takes a `SimModel` for now, because `ResolvedAircraft` comes with [#7](https://github.com/LukasReindlGit/drone-simulator/issues/7)/[#8](https://github.com/LukasReindlGit/drone-simulator/issues/8). `params()` returns a `ParamSet` that `formatParamFile` writes in SITL's `--defaults` format. The one profile, `COPTER_TAILSITTER`, refuses a model whose rotors do not match ArduPilot's quad X tailsitter layout (`checkQuadXTailsitter`). It also computes `Q_M_THST_HOVER` from the weight and the thrust curves.
- Since [#27](https://github.com/LukasReindlGit/drone-simulator/issues/27) the profile derives every hover-related parameter from the model, scaled from a reference airframe: the hand-written X-wing of #6, which flew on SITL with the firmware's own defaults. `Q_M_SPIN_MIN` is the command at which all rotors lift the reference's 0.2003 of the weight (`motorModel`; `Q_M_SPIN_ARM` follows it down if needed). `Q_M_THST_HOVER` is ArduPilot's thrust fraction at the hover command under that motor model. The rate gains `Q_A_RAT_{RLL,PIT,YAW}_{P,I,D,FF}` are the firmware's defaults times α_ref/α, where α is the control authority at hover (`controlAuthority`: angular acceleration per unit of rate controller output, through the mixer, the motor model and the rotor curves). That keeps the loop transfer function, and with it crossover and phase margin, equal to the reference's. The reference gets exactly the defaults (a host test). `params()` throws if `Q_M_SPIN_MIN` would exceed 0.3 or the hover throttle would leave ArduPilot's 0.125..0.6875, because the firmware cannot fly such an aircraft.
- `PilotInput` lives in `protocol`, since the browser sends it and the host consumes it. `firmware-ardupilot` now depends on `protocol` (a leaf) for that type, so the profile's `rc()` can take it. The arrows above are unchanged otherwise.
- `PilotSource`, the scripted `HoverScript`, a minimal free-run loop `runFreeRun` and a crash check from contact points live in `host`. The session state machine, real-time pacing and the recorder came with [#9](https://github.com/LukasReindlGit/drone-simulator/issues/9) (section 8).
- A read-only MAVLink reader (`MavlinkStatusClient`: armed state, mode, status texts) lives in `firmware-ardupilot`, with the other firmware specifics. The session's full MAVLink client replaces or extends it later.

Inside `physics`, forces come from a list of `ForceSource`s (gravity, rotor, aero, contact) built from the `SimModel`. That list is an internal detail, not a cross-module contract. Milestone 1 already has four kinds of force, so this is not speculative.

As built in [#15](https://github.com/LukasReindlGit/drone-simulator/issues/15) (method and approximations: [08](08-aerodynamics-and-mass.md), "In flight"):

- `SimModel.aero` is optional: `{ tables, panelAreaM2, washed }`, the baked tables, the planform area of all wing panels and, per rotor with a propeller diameter, the wing area in its slipstream (`WashedArea`: area, centroid, distance behind the disc, slipstream velocity ratio). `compileAircraft(loaded, { aero: tables })` fills it (`washedAreas` in `design/src/prop-wash.ts`); without tables there is no aerodynamic force, as before. `Rotor.propDiameterM` is now used by a force (the wash), not only for drawing.
- `physics/src/aero.ts`: the aero `ForceSource` (trilinear interpolation, moments shifted from the tables' reference point to the CG, prop wash from momentum theory). `checkSimModel` checks the tables (every direction covered, shape, finite values) and the washed areas. `Environment` gained `airDensityKgPerM3` (ISA sea level in `STANDARD_ENVIRONMENT`).
- The host decides which tables an aircraft flies (`findAeroBake`: current, stale or none) and passes them to `compileAircraft`. `fly-main.ts` and the closed-loop hover test fly the example's bake; `compileExampleAircraft()` stays without aerodynamics unless asked, so unit tests do not depend on the git-ignored `baked/`. Everything else (the session and gamepad SITL tests, the tests on `FakeFirmware`) flies without aerodynamics.

## 4. The flight loop

### Lockstep and the clock

ArduPilot SITL, started with `--model JSON:<host-ip>`, sends a binary servo packet over UDP to port 9002. It waits for a newline-framed JSON reply and moves its own clock to the `timestamp` in that reply. So the physics owns time, and SITL cannot drift away from it.

```mermaid
sequenceDiagram
  participant S as SITL (ArduPlane)
  participant L as firmware link
  participant SE as session
  participant P as physics + sensors
  participant G as gateway → browser
  loop every frame (frame_rate = SIM_RATE_HZ, SITL default 1200 Hz)
    S->>L: servo packet {magic, frame_rate, frame_count, pwm[16]}
    L->>SE: FirmwareFrame (or duplicate / reset / timeout)
    SE->>P: step(1/frame_rate, actuators from OutputMap, env)
    P-->>SE: truth state, SensorFrame, events
    SE->>L: reply(SensorFrame, rc from latest PilotInput)
    L->>S: JSON line {timestamp, imu, position, velocity, quaternion, battery, rc}
    SE-->>G: every ~16 ms: state snapshot
  end
```

Rules for the link:

- **Duplicate `frame_count`:** resend the previous reply and do not step. SITL re-sends when it gets no answer. A duplicate of a frame that has not been answered yet (the session is still stepping it) is dropped.
- **`frame_count` goes back or restarts:** SITL was restarted. Reset the physics to the spawn state. The link also treats any packet from a different address or port as a restart, whatever its `frame_count`, drops queued frames of the old instance, and drops a reply to a frame that was being stepped when the restart arrived.
- **Gap in `frame_count`:** log it and continue. The integration step comes from `frame_rate`, not from the gap.
- **Timeout:** no new frame for 2 s gives a `timeout` event (section 8). SITL re-sends an unanswered packet after about 1.1 s, so one lost reply recovers well inside that window.
- **Always send `quaternion`, never Euler `attitude`.** A hovering tailsitter sits at about 90° pitch, which is gimbal lock for Euler angles. When both are sent, ArduPilot uses the quaternion.
- `imu.accel_body` is **specific force** as an accelerometer measures it. At rest it reads `[0, 0, -9.81]` in FRD, not zero.
- Values are checked before sending (see section 8). SITL stops if a required field is missing, so a NaN must never reach it.

**Pacing.** The session has two modes:

- *real-time:* sleep until wall clock catches up with sim time.
- *free-run:* no sleep. Used for tests and later for batch evaluation.

Lockstep means an overrun (a GC pause, a slow step) only slows the simulation. It never desyncs it. The host reports the real-time factor to the browser so this is visible.

**Parameters.** For every session the firmware profile writes a complete parameter file from the aircraft. SITL starts with that file as defaults and a wiped EEPROM, so no hidden firmware state carries over between sessions. Tuning changes are saved as overrides in the aircraft file (section 6).

**MAVLink.** The host connects to SITL's MAVLink TCP port. It reads armed state, flight mode and status texts and shows them in the browser. An external ground station (Mission Planner, QGroundControl) can connect to a second port as a debugging aid for free.

### Gamepad path

1. The browser polls the Gamepad API from a 50 Hz timer (not the animation frame, which a hidden tab stops). It maps the "standard" gamepad layout to a firmware-agnostic `PilotInput`: roll, pitch, yaw, throttle, plus buttons for arm and flight mode (`packages/web/src/pilot-input.ts`; the page shows the mapping). Without a gamepad the keyboard flies. A gamepad that was flying and disappears sends nothing, until a key is pressed. It sends at about 50 Hz, with a sequence number.
2. The host keeps only the latest `PilotInput`. Each frame, `FirmwareProfile.rc()` turns it into RC PWM channels, and they go out in the JSON reply's `rc` object (`rc_1`…`rc_12`).
3. ArduPilot reads those channels as a normal RC receiver.

Arm and mode buttons become RC switch channels, configured by the profile's parameters, so the pilot uses the aircraft exactly like a radio. The physics is not in this path at all, which keeps the rule from [the simulation concept](03-simulation.md): stick input goes to ArduPilot.

Why not MAVLink `RC_CHANNELS_OVERRIDE`? The JSON route delivers sticks in step with sim time, works the same in free-run, and reuses one socket.

### Browser transport

One WebSocket, JSON messages, each with `"v": <protocol version>` and `"type"`:

```jsonc
// host → browser, ~60 Hz while flying
{ "v": 1, "type": "state", "t": 12.3025, "pos_ned": [0.1, -0.2, -3.05],
  "q_ned_frd": [0.707, 0, 0.707, 0], "motors": [0.52, 0.55, 0.51, 0.54], "rtf": 0.99 }
// browser → host
{ "v": 1, "type": "pilot", "seq": 812, "roll": 0.0, "pitch": -0.1, "yaw": 0.0, "throttle": 0.48,
  "buttons": { "arm": true, "mode": 1 } }
// host → browser, on change: session state, MAVLink mode/armed/statustext, file events, crash reports
```

As built in [#10](https://github.com/LukasReindlGit/drone-simulator/issues/10) (`packages/protocol/src/messages.ts`, `packages/host/src/gateway.ts`, `packages/web`):

- The protocol package has the v1 types and `parseMessage` / `encodeMessage` (hand-written validation, no dependency; `ProtocolError` names the bad field; a non-finite number is refused when encoding instead of becoming `null`). Messages host → browser: `state` (as above), `session` (`state` of the session, `detail` for a crash or failure, `armed` and `mode` as reported by the firmware, `null` while unknown) and `aircraft` (name, `cg` in the body frame, the skeleton's wings as four corners each, the motors in the order of `state.motors`, each optionally with its `prop_diameter` from the propulsion part (#40, so the browser draws the real propeller size); since [#34](https://github.com/LukasReindlGit/drone-simulator/issues/34) optionally the `fuselage` as nose, tail and diameter and the `flaps` as four corners each with their `wing`, added without a version bump; since [#15](https://github.com/LukasReindlGit/drone-simulator/issues/15) optionally `aero`: the bake level in use, `quick`, `full` or `none`, whether it is `stale`, and its `solver`, shown in the HUD). Browser → host: `pilot` only. The attitude is `[w, x, y, z]`, body FRD to NED.
- The gateway serves `packages/web/site` (the Vite build) and the WebSocket at `/ws`, on `127.0.0.1` by default. It is driven by the session's callbacks (`onState`, `onFrame`) and publishes a snapshot whenever 1/60 s of simulation time has passed since the last one (at 400 Hz: every 7th frame, 57 Hz). A browser that connects gets the aircraft and the session at once. A slow client misses snapshots instead of lagging. Pilot messages are kept by sequence number per connection (older ones are dropped); `gateway.pilotSource` is a `PilotSource` for the session. When no pilot message has arrived for 0.5 s of wall-clock time (browser closed, gamepad gone, network down; but not before the first message), `gateway.pilotSource` returns the last input with `PilotInput.failsafe` set, and the firmware profile turns that into failsafe RC (section 8).
- `armed` and `mode` come in through `gateway.setFirmwareStatus`. Wiring the MAVLink client's heartbeat to it belongs to the host's entry point (since #22: `fly-main.ts`, below); the end-to-end test below injects fixed values and does not claim they came from SITL.
- The web app (`packages/web`): `nedToThree` / `nedToThreeQuat` (`coords.ts`, the render world of section 5: x = East, y = Up, z = South; unit tests against hand calculations), `AircraftView` (wings as quads from the skeleton, the fuselage when the aircraft has one, flaps as thicker slabs in their own colour, motor discs coloured by command, pivoting at the CG), `SnapshotBuffer` (renders one snapshot behind and interpolates, slerp for the attitude), `hudText`, and the page. `scripts/web-e2e.sh` builds it and runs `gateway-browser.test.ts` in a headless Chromium (`docker/browser`) while the session flies on `FakeFirmware`; CI runs it as the `web-e2e` job.

As built in [#22](https://github.com/LukasReindlGit/drone-simulator/issues/22) (fly with the keyboard on a little map, `scripts/fly.sh`):

- **Protocol v1, extended without breaking older messages:** `state` carries `vel_ned` (the CG velocity, for the HUD's speed and climb rate). `session` carries `ready_to_arm` (MAVLink `SYS_STATUS`: the pre-arm-check bit `MAV_SYS_STATUS_PREARM_CHECK` of present and health, decoded by `MavlinkStatusClient`) and `text` (the firmware's newest status text). The browser may also send `reset`: start the flight over on the pad. A gateway without an `onReset` callback treats it as a protocol error.
- **The host's entry point** is `packages/host/src/fly-main.ts` (`FlyHost` in `fly.ts`). It flies the example aircraft on a SITL that the script started (`ExternalSitlLauncher`: JSON link and MAVLink on 127.0.0.1 in SITL's network namespace, and the parameter file SITL was started with must equal the profile's). It wires the MAVLink status into `gateway.setFirmwareStatus`.
- **Process supervision, a change to section 2** ("SITL … started and stopped by the host"): for `fly.sh` the *script* starts and stops SITL, like the SITL tests do. A reset makes the host exit with code 75, and the script then starts a fresh SITL (wiped EEPROM) and a fresh host; the page reconnects by itself. This needs only Docker on the machine and gives every flight a firmware without hidden state, at the price of a few seconds per reset. `DockerSitlLauncher` (the host starts SITL itself) stays for a host that runs where the Docker CLI is.
- **Start-up pacing:** the firmware needs about 50 s of simulation time before it will arm (EKF3 waits for GPS, section 14). `Session.setPacing` switches the pacing of a running flight; `FlyHost` runs the start-up in free-run and switches to real time once the pre-arm checks pass (or the firmware is armed, or after 120 s), so the pilot waits a few seconds instead of a minute. Seen on SITL: pre-arm checks passing at 50.2 s.
- **Beginner mode** ([#32](https://github.com/LukasReindlGit/drone-simulator/issues/32), the default; the "Advanced controls" switch, remembered in `localStorage`, shows the earlier panel and key table unchanged). `packages/web/src/beginner.ts` is a small pure, unit-tested state machine (`FlightAssist`: idle, starting, climbing, hovering, landing) fed by the session's `state`, `ready_to_arm`, `armed`, `mode` and the page's height above the ground. **Take off** (key `T`, also on the touch layout) waits for the pre-arm checks, selects QLOITER (it holds height and position, so a released arrow key means standing still; the issue only said "the hover mode"), arms, climbs with a throttle that eases off over the last 1.5 m to about 3 m, and holds; **Land** (`L`) selects QLAND and, if the firmware has not disarmed 3 s after touching down, drops the arm switch. W/S (the left touch stick up/down) climb and descend with a throttle that springs back to the hold position (`PilotController.beginner`, `TouchSticks.sprung`); pushing up or down hands the climb to the pilot, pushing up while landing cancels the landing. The assist only moves the same arm and mode switches and the throttle as the advanced layout; the host, the protocol and the firmware profile are unchanged. The throttle offsets (+0.25 climb, -0.15 descent, 0.25 automatic climb) are named choices, not physical constants: descent is kept small because full-down throttle descends at about 2 m/s, which is a crash (#22). A new login takes over the flight from an older one (one shared password: every login is the owner); the older page is closed with code 4001 and says it was replaced. Without the password nobody connects (unchanged). Not verified: feel on a real phone.
  **Fly like a plane** ([#37](https://github.com/LukasReindlGit/drone-simulator/issues/37), key `F`, a button on the beginner screen and the touch layout; **Hover**, key `H`, takes its place in plane flight). The assist gets four more phases: `ascending` (hover mode and the automatic climb to `PLANE_HEIGHT_M` = 40 m, because the 3 m of the take-off is no height to tip over at: the flown transition test of #36 tips over at 40 m, where the tip-over sinks about 2 m and the tip back climbs about 24 m), `tipping` (mode switch position 3, CRUISE, until the nose is 60° from straight up, given up after 20 s), `plane` and `returning` (QLOITER until the nose is within 20° of up). The tilt comes from the state message's quaternion (`tiltDeg`, `flight-data.ts`); 60° and 20° are the thresholds of the host's `TransitionScript`. **Land** from any of these phases first returns to the hover mode and selects QLAND once the nose is up (a landing mode selected while the nose is down is not a flown case). In plane flight the controls change meaning, shown on screen as text, in the key table (`PLANE_MAPPING`) and in the touch stick labels: ←/→ steer (roll), ↑ dive and ↓ climb (pitch, the same sign as in hover, ArduPlane CRUISE holds the altitude with the stick centred), W/S the throttle (`PLANE_SPEED_THROTTLE` = 0.2 either side of the mid stick, a named choice). The chase camera sits 0.15 s of flight further back per m/s of speed and follows with a shorter lag as the speed grows (`chaseTauS`, named choices). Only the `plane` mode position uses the firmware profile's fourth `MODE_SWITCH` entry (#36); the host and protocol are unchanged. Not flown: what W/S do to the airspeed (the page sends the stick, the firmware's CRUISE decides); not verified: feel on a real phone.
- **Phone controls** ([#26](https://github.com/LukasReindlGit/drone-simulator/issues/26)): two on-screen thumb sticks in a landscape layout, the third source of the same `PilotInput` (a gamepad wins, then touch when switched on, else the keyboard; the host is unchanged). `packages/web/src/touch-sticks.ts` is the pure mapping (finger position to roll, pitch, yaw, throttle; unit-tested): the sticks are floating (the landing point is the centre, so no jumps), the left stick's throttle stays where the finger left it and moves relative to it (two radii of travel for 0..1), roll, pitch and yaw spring back and use the gamepad's dead zone, offsets clamp so a finger sliding off a stick keeps it (pointer capture). `touch-ui.ts` is the Pointer Events glue, with full screen and a screen wake lock requested on the first touch (each failure is ignored). Tab hidden, `pointercancel`, blur or rotation release both fingers: neutral roll, pitch and yaw; the throttle stays (raising it to "hold height" on the ground would be a take-off). The touch UI shows on a coarse-pointer device and can be toggled by hand (remembered in `localStorage`); portrait shows a "turn your phone sideways" cover. `packages/host/src/touch-browser.test.ts` (run by `scripts/web-e2e.sh`) drives it in an emulated touch device with CDP multi-touch on `FakeFirmware`, not SITL. Screenshots: `docs/img/phone-landscape.png`, `docs/img/phone-portrait.png`. Not verified: feel on a real phone, and 60 fps on a phone GPU (the test only measured 39 frames/s in software rendering with the CPU slowed 4x).
- **Remote access** ([#28](https://github.com/LukasReindlGit/drone-simulator/issues/28)): the host can sit behind a reverse proxy that terminates HTTPS, still listening on 127.0.0.1 (README, "Flying from a phone over the internet"). `packages/host/src/auth.ts` is the logic, with an injected clock and no server, and is unit-tested. It holds the configuration from the environment (`DRONE_SIM_REMOTE=1`, `DRONE_SIM_PASSWORD_FILE` or `DRONE_SIM_PASSWORD`, `DRONE_SIM_ORIGIN`, `DRONE_SIM_TRUSTED_PROXY_HEADER`, `DRONE_SIM_BASE_PATH`); `fly-main.ts` refuses to start in remote mode without a password of at least 12 characters. The password check compares HMACs of equal length in constant time. The session cookie is `v1.<expiry>.<random id>.<HMAC-SHA256>` (12 h; `HttpOnly`, `Secure`, `SameSite=Strict`, path = the prefix). It is signed with a key derived from the password (scrypt), so a login survives the host restart of every reset, and a new password ends every login. Logouts are revoked ids, kept in a file (`DRONE_SIM_REVOKED_FILE`; `fly.sh` uses `.cache/remote-revoked.json`) so a restart does not bring them back. `LoginLimiter` allows one attempt per second per client address; from the 5th failure it locks the address out for 30 s, doubling per failure up to 1 h. An attempt counts as a failure from the moment it is admitted, before its body is read, and a right password clears it, so login requests that hold back their bodies cannot slip past the lockout together. `DRONE_SIM_REMOTE` must be `1`, `0` or unset, and both `fly.sh` and the host warn when no trusted proxy header is set. IPv6 counts per /64, and the address comes from the trusted proxy header's last entry. The gateway uses it all only when `GatewayOptions.remote` is set. Every route except `login`, `login.css` and the `logout` POST needs a valid cookie: the page itself redirects to the login, anything else gets 401. The WebSocket upgrade needs the cookie and `Origin` equal to the configured origin, and so do the login and logout POSTs. One browser flies at a time: a second login's connection is opened and then closed with code 4000 and a reason the page shows. The same login connecting again replaces the old connection (4001). An expired or logged-out login is closed with 4002, and the page goes to the login. WebSocket pings every 5 s drop a vanished phone, so it does not hold the place. In both modes, every response carries a Content-Security-Policy without `unsafe-*` (the page's CSS moved from an inline `<style>` to `packages/web/src/style.css`), `X-Frame-Options`, `nosniff`, `Referrer-Policy: same-origin` (with `no-referrer`, form posts would carry `Origin: null`), COOP, CORP and a `Permissions-Policy`; HSTS is added in remote mode only. The URL path prefix works in both modes: the Vite build uses relative URLs (`base: "./"`) and the page opens `ws` relative to itself. Tests: `auth.test.ts`, `gateway-remote.test.ts` (real HTTP and WebSocket on 127.0.0.1), and `scripts/fly-e2e.sh --remote` (`fly.sh --remote` on real SITL: login through the page, a second browser turned away, the flight and the reset with one login, logout). Not verified: a real reverse proxy and a real phone over the internet.
- **The web app** follows [the art direction](09-art-direction.md): `theme.ts` holds every colour (the page's CSS gets them as variables), the outline width and the toon bands. `toon.ts`: `MeshToonMaterial` with a three-band gradient map, and inverted-hull outlines of fixed pixel width; static scenery is merged into a few meshes. `world.ts`: the map (pad, ring gates, trees, a town, a lighthouse, a pond, hills, clouds, gradient sky, fog) and the shadow blob. `camera.ts`: chase, pilot-on-the-ground and top views (`C`). `flight-data.ts`: height of the lowest skeleton point above the ground, ground speed, climb rate, heading (also through a tailsitter's 90° pitch). The keyboard throttle now stays where W/S leave it (`Space`: centre, hold height); `R` sends `reset`. The arm switch follows the firmware: when it disarms by itself (after landing) the switch goes down, so the next `Enter` is a rising edge; a second `Enter` while the firmware stayed disarmed (refused before its pre-arm checks passed) drops the switch for 0.3 s first, longer than ArduPilot's 200 ms switch debounce. It never does so while the firmware is armed, since a low ARMDISARM switch disarms.

The browser renders at its own frame rate, interpolating between the last two snapshots. JSON at 60 Hz is small (well under 50 kB/s). A binary encoding is a later optimization behind the same message types.

## 5. Coordinate frames and units

**Units.** SI everywhere inside the code: m, kg, s, N, rad, V, A. There are two exceptions:

- PWM in µs, only inside the firmware link and profile.
- Units shown in the UI, e.g. mm, g and degrees.

In the aircraft file every dimensional key carries its unit as a suffix (`span_m`, `mass_kg`, `sweep_deg`). The loader converts to SI and radians. This keeps the file readable and still unambiguous.

**Frames.**

| Frame | Convention | Used by |
|---|---|---|
| World | NED, local tangent plane, origin at the spawn point | physics, ArduPilot JSON |
| Body / design | FRD: x forward **in cruise**, y right, z down. Origin at a fixed design datum (the nose point of the skeleton) | aircraft file, design, physics, ArduPilot |
| Mesh | glTF: +Y up, +Z forward, +X left, meters | skin and reference files, Blender (via its glTF importer), Three.js |
| Render world | Three.js: x = East, y = Up, z = South (right-handed) | browser only |

Decisions that matter for the tailsitter:

- **The body frame is the fixed-wing frame.** ArduPilot's tailsitter guide says AHRS orientation and level calibration are set up for fixed-wing flight. So a tailsitter standing on its tail has pitch ≈ +90°. Physics, sensors and firmware all agree on this without special cases.
- **The skin is modeled in cruise orientation** (nose forward, horizontal) in Blender. The simulator stands it up for display.
- There are exactly two hand-written conversions, `frdToGltf` and `nedToThree`, and both have unit tests. Blender's built-in glTF importer and exporter handle the Z-up conversion, so we write no Blender-specific math.

## 6. The aircraft file format

This answers [open question 6](06-open-questions.md). An aircraft is a **directory**, so it is git-friendly and diffs well:

```
xwing-01/
  aircraft.yaml          # the source of truth for skeleton, parts, mounts, firmware overrides
  skin/skin.glb          # written by Blender (owned by Blender)
  skin/skin.blend        # optional Blender source, binary
  reference/skeleton.glb # generated by the sim for Blender, not hand-edited, may be git-ignored
  reference/manifest.json
  baked/                 # generated: mass properties + aero tables, keyed by input hash
```

```yaml
format: drone-sim/aircraft
version: 1                       # integer, bumped on any incompatible schema change
name: xwing-01
skeleton:
  template: x-wing-tailsitter    # templates are code. The file stores their parameters, not the expansion
  params: { span_m: 0.52, root_chord_m: 0.12, tip_chord_m: 0.08, x_angle_deg: 90 }
parts:                           # snapshot of catalog values, so a catalog edit never silently changes a design
  battery:   { catalog: lipo-4s-1500, mass_kg: 0.185, size_m: [0.075, 0.035, 0.032], capacity_ah: 1.5 }
  motor:     { catalog: m2306-1700kv, mass_kg: 0.032, thrust_curve: [[0, 0], [0.5, 4.1], [1.0, 9.8]] }
mounts:
  - { id: bat, part: battery, position_m: [0.06, 0, 0.0], rotation_deg: [0, 0, 0] }
  - { id: m1, part: motor, slot: motor_1 }   # motor positions come from skeleton slots
skin:
  file: skin/skin.glb
  modeled_against: 3f9c2a        # skeleton revision hash at export time
  print: { material: lw-pla, walls: 2, infill: 0.05 }   # input to the mass bake
firmware:
  profile: ardupilot-copter-tailsitter
  param_overrides: { Q_A_RAT_RLL_P: 0.18 }
extensions: {}                   # free-form, kept on round trip, for experiments before they enter the schema
```

**Validation.** Validation is strict and happens on load. One schema (zod) serves the browser and the host, and also emits a JSON Schema for editors. A file either loads completely or is rejected with path-specific errors like `mounts[0].position_m: expected 3 numbers`. Unknown keys outside `extensions` are errors, so a typo cannot silently do nothing.

**Versioning.** `version` is one integer. Every change gets a pure migration function `vN → vN+1`, plus a fixture file from the old version in the tests. Loading runs the chain of migrations; saving always writes the newest version. A host that sees a version newer than it knows refuses to load the file instead of guessing. Additive, optional fields don't require a bump.

As built in [#7](https://github.com/LukasReindlGit/drone-simulator/issues/7):

- `packages/aircraft` parses, migrates, validates and serializes the text of `aircraft.yaml`; `packages/catalog` owns the part schemas (which `aircraft` imports) and the parts data in `packages/catalog/data/`. Neither does file I/O: `packages/host/src/aircraft-store.ts` reads the files.
- Templates are code in `design`, so `design` also owns their parameter schemas. `loadAircraft(text)` in `design` is the complete load: file schema, then template parameters and the slots that mounts refer to.
- The loaded `Aircraft` keeps the file's keys and unit suffixes, so that saving is exact (no degree → radian → degree rounding). Conversion to SI and radians happens where the values are used: template expansion now, the `SimModel` compiler in [#8](https://github.com/LukasReindlGit/drone-simulator/issues/8).
- Every part snapshot has a `kind` (`battery`, `propulsion`, `component`; `servo` since #35). A `propulsion` part is a motor together with its propeller, because a thrust test belongs to that combination; it stores the published test points `[throttle, thrust N, current A]`. The YAML example above is the original sketch; `examples/x-wing-tailsitter/aircraft.yaml` is a real v1 file.
- No JSON Schema is emitted yet.

As built in [#8](https://github.com/LukasReindlGit/drone-simulator/issues/8) (in `design`, no I/O):

- `compileAircraft(loaded, { structure? })` returns the `SimModel` and the design warnings. `aircraftMass` (`mass.ts`) sums the mounted parts with an optional structure contribution (the future mass bake's result) into mass, CG and inertia about the CG. A part with `size_m` is a uniform box, one without is a point mass. Its centre sits at `position_m`, turned by `rotation_deg = [roll, pitch, yaw]`, read as the aerospace Z-Y-X sequence (yaw, then pitch, then roll); a part in a slot is aligned with the body axes.
- A `propulsion` part must sit in a motor slot: the slot gives its rotor the position, thrust axis, spin and `actuatorId`. `loadAircraft` rejects a free-mounted one. `rotorCurves` (`propulsion.ts`) turns the published test into thrust, torque and current curves. Every step that fills a gap is named there (one-point tests, torque from Kv).
- Contact points come from the template (`Skeleton.contacts`). Their material and the battery's voltage curve and resistance are named placeholders in `compile.ts`, until the file has fields for them.
- Warnings: thrust-to-weight ≤ 1, a CG outside the rotors' footprint (hover balance with parallel thrust axes and at least three rotors off one line; a single rotor or a twin holds attitude with control surfaces, so the test does not apply), a propulsion test on a different cell count than the battery, and a test that ends below full throttle. A longitudinal CG limit for wing-borne flight needs the aero tables ([#15](https://github.com/LukasReindlGit/drone-simulator/issues/15)).

As built in [#27](https://github.com/LukasReindlGit/drone-simulator/issues/27):

- The file has an optional `structure: { mass_kg, cg_m, inertia_kg_m2? }`, added without a version bump: the printed structure's mass, CG (FRD from the nose datum) and inertia tensor about that CG, entered by hand until the mass bake exists. The tensor is a 3 × 3 list of rows and must be symmetric and physically possible (`inertiaIsPhysical`: Σ = tr(I)/2·E − I positive semidefinite, which for a diagonal tensor are the triangle inequalities). Without it the structure is a point mass. `compileAircraft` uses the file's value unless `options.structure` (the mass bake, [#13](https://github.com/LukasReindlGit/drone-simulator/issues/13)) is given, which replaces it.
- `examples/x-wing-tailsitter` is a 70 cm, 1.1 kg X-wing: the 4S 1800 mAh pack, four F2004 3000KV motors with 4" propellers (an 11-row published 4S test, catalog `tmotor-f2004-3000kv-gf4023`) and a hand-entered 0.81 kg structure estimate. Thrust-to-weight 3.2, hover at a motor command of 0.49, inside the measured table.
- The closed-loop hover flies the compiled example; the hand-written model in `packages/host/src/xwing-tailsitter.ts` stays as the firmware profile's reference airframe (section 3).

As built in [#34](https://github.com/LukasReindlGit/drone-simulator/issues/34) (the airframe of [docs/10-airframe-concept.md](10-airframe-concept.md)):

- Template `x-tail-tailsitter`: a round fuselage (`body_length_m`, `body_diameter_m`) from the nose datum back along −x; a main X of four fixed panels (`wing_span_m`, `wing_root_chord_m`, `wing_tip_chord_m`, leading-edge `wing_sweep_deg`, `wing_x_angle_deg`, `wing_position` = where the middle of the root chord sits as a fraction of the length, default half way) whose roots sit on the body surface; a tail X of four arms flush with the end of the body (`tail_span_m`, `tail_chord_m`, `tail_x_angle_deg`), each with a flap on its trailing edge (`tail_flap_chord_fraction`) and a motor slot at its tip's leading edge, thrusting along the nose. Motor numbers and spins are the quad X's of the old template (`X_ARMS` in `templates.ts`).
- Contacts: the tail tips' trailing edges are the gear; the nose, the tail tips' leading edges and every main wing tip are structure. Lying on its belly, the main X's lower tips reach the ground first, so a belly landing is a crash.
- `Skeleton` gained two optional fields, `fuselage` (nose, tail, diameter) and `flaps` (four corners each, the hinge line in place of the leading edge, and the wing they belong to). The tail arms are listed in `wings` after the main panels (`wing_1..4`, `tail_1..4`). The flaps were shape only until [#35](https://github.com/LukasReindlGit/drone-simulator/issues/35) (below).
- The skeleton is also the reference geometry for Blender (section 7): the fuselage and flaps are in it, so the `reference/skeleton.glb` export gets them from the skeleton. That writer does not exist yet.
- `examples/x-tail-tailsitter` is the default example (`DEFAULT_EXAMPLE` in `packages/host/src/example-aircraft.ts`), flown by `scripts/fly.sh` and every SITL test: 45 cm long, 12 cm body, 50 cm main X, 26 cm tail X, the same 4S 1800 mAh pack (in the fuselage, ahead of the main wing's root) and four F2004 3000KV motors as the X-wing, and a hand-entered 0.71 kg structure estimate (fuselage shell, main X, tail X, electronics; worked out in the file). 0.998 kg, thrust-to-weight 3.6, hover at a motor command of 0.44, CG on the centreline inside the motors (no design warnings). `examples/x-wing-tailsitter` stays as a simple test aircraft for the old template.

As built in [#35](https://github.com/LukasReindlGit/drone-simulator/issues/35) (the tail flaps as actuators; method and approximations of the force: [08](08-aerodynamics-and-mass.md), "Flaps"):

- Part kind `servo` (`mass_kg`, optional `size_m`, `speed_s_per_60deg`: the datasheet's no-load time for 60°). The x-tail template has a **flap slot** per flap (`Skeleton.slots` now holds `MotorSlot | FlapSlot`; `flap_1..4`, actuators `flap1..4`, the servo's mass at the middle of the hinge line); each `Flap` carries its `actuatorId` and `chordFraction`. A servo must sit in a flap slot and a flap slot takes only a servo; its mount carries **`deflection_deg: [min, max]`** (min < 0 < max, degrees about the hinge, positive right-handed from root to tip), which only such a mount may have. All of it optional and additive: no version bump; a flap without a servo stays at neutral.
- `SimModel.flaps?: FlapActuator[]` (`compileAircraft` via `flapActuators` in `design/src/flaps.ts`): actuator, hinge and chord axes, the panel's force point (quarter chord at the area centroid's span station), area, mean chord and effective aspect ratio (`panelGeometry`), chord fraction, travel in rad, servo rate in rad/s and the panel's area in each rotor's slipstream (`washedAreas` of that panel). Flaps do not depend on an aero bake.
- Physics: `flapSource` (`physics/src/flap.ts`) and a rate-limited servo per flap inside `RigidBodyPhysics` (`commandedDeflectionRad`, `servoStep`). `ForceSource.wrench` takes the flap deflections as an optional fourth argument; `TruthState.flapDeflectionsRad` reports them (optional in the type, always set by `RigidBodyPhysics`). Servo commands are −1..1 as the contract always said.
- Firmware (`firmware-ardupilot/src/x-tail-flaps.ts`): ArduPlane has no four-surface X-tail mixer, but its differential spoiler outputs (SERVOn_FUNCTION 16, 17, 86, 87 with DSPOILER_OPTS 3) each mix aileron, elevator and rudder with their own signs, which are the four sign patterns of an X tail. The profile maps SERVO1..4 to flap1..4 with the reversals that make each copter-frame axis turn the aircraft on that axis only (checked in the tests with the physics' own flap force) and writes the mixer parameters out. The flaps' moment per unit of rate controller output at hover (in the motors' slipstream) is added to the control authority, so the rate gains are scaled for motors and flaps together. Without flaps the profile is unchanged (SERVO1..4 function 0).
- Protocol: `state` gained optional `flap_commands` (−1..1) and `flap_angles` (rad, same sign convention as `deflection_deg`) in the order of the aircraft message's `flaps`, without a version bump. The web app turns each flap slab about its hinge line by its angle.

As built in [#36](https://github.com/LukasReindlGit/drone-simulator/issues/36) (hover to plane flight and back on ArduPlane SITL; numbers and tuning steps: [08](08-aerodynamics-and-mass.md), "Plane flight"):

- Design: `stallSpeedMps`, `neutralPointX` and `smallestStaticMargin` (`design/src/aero-analysis.ts`) read the aero tables; a model with tables gets the design warning `cg-behind-neutral-point` when its CG is behind the neutral point at any baked airspeed it can fly at (from the stall speed up). The example carries it: its CG is 1.4 cm behind, which the firmware flies.
- Firmware: with aero tables the profile puts CRUISE on FLTMODE2 (RC5 1295 µs, `MODE_SWITCH` index 3, not a position of the 3-position switch; `rc()` selects it only by that exact index, any other value past the switch still clamps to QLAND) and writes `ARSPD_USE`, `AIRSPEED_MIN/_CRUISE/_MAX`, `TRIM_THROTTLE` (`fixedWing`, `firmware-ardupilot/src/fixed-wing.ts`) and `Q_TAILSIT_RAT_FW`. Without tables FLTMODE2 stays QHOVER and none of these are written. `Q_TAILSIT_ENABLE 2` stays: the copter rate controller flies the plane modes too, on motors and flaps, with the plane's attitude loops feeding it.
- Physics: a rotor's thrust falls with the inflow along its axis (`thrustInAxialFlowN`, momentum theory at constant power).
- Host: `TransitionScript` (`pilot.ts`) and `transition-sitl.test.ts`, run by `scripts/sitl-transition.sh` (CI: after `sitl-hover.sh`). `compileBakedExample()` (`example-aircraft.ts`) is the example with its current bake, which the parameter file is written for; `hover-params.test.ts` compares the whole file when the bake is there (always in `sitl-hover.sh` and `sitl-transition.sh`) and, without it (`scripts/check.sh` in CI), every parameter that does not come from the tables. `sitl-session.sh` and `sitl-gamepad.sh` bake first and fly the example with its bake. `scripts/fly.sh` already baked first; if that bake fails, the profile's parameters for what the host then flies (a stale bake, or none) need not match the checked-in file any more, and the launch fails with "not the parameter set the profile makes for this aircraft", where before it flew without the tables.

**Why template parameters, not expanded geometry?** "Longer wings" stays one number, and the design remains editable. A new airframe type is a new template, see section 10. Free-form skeletons, if ever needed, become a template whose parameters *are* an explicit list of surfaces and slots.

## 7. Blender sync

This answers [open question 7](06-open-questions.md) for milestone 1: **explicit and file-based, with a file watcher on the host.** There is no live socket.

```mermaid
sequenceDiagram
  participant W as browser
  participant H as sim host
  participant D as aircraft directory
  participant B as Blender addon
  W->>H: open in Blender
  H->>D: write reference/skeleton.glb + manifest (skeleton revision)
  B->>D: "Load reference": import into a locked collection
  Note over B: designer models the skin around it
  B->>D: "Sync skin": export the Skin collection to skin/skin.glb + revision it was built on
  D-->>H: file watcher: skin changed
  H->>W: skin_changed → reload mesh
```

- The reference contains wing planforms, motor discs, boxes for every mounted part and a CG marker. The addon puts them in a collection that cannot be selected or edited. Each side writes only its own files, which enforces the "neither side overwrites the other side's layers" rule from [the aircraft model](02-aircraft-model.md).
- The addon is small (two buttons). It never parses `aircraft.yaml`, so schema changes do not break it. If the addon is broken, Blender's built-in glTF import and export are a manual fallback.
- **Drift:** if the skeleton changes after the skin was made, the browser warns "skin was modeled for an older skeleton". It does not block. Clicking "Load reference" again in Blender updates the guides.
- A live link (the addon talks to the host's WebSocket) can come later. It replaces only the trigger. File ownership stays the same.

## 8. Failure handling

The host runs a session state machine. Every failure lands in a named state that the browser shows. Nothing fails silently.

```mermaid
stateDiagram-v2
  [*] --> Idle
  Idle --> Starting: Fly
  Starting --> WaitingForFirmware: params written, SITL started
  WaitingForFirmware --> Flying: first servo packet
  WaitingForFirmware --> Failed: no packet within timeout
  Flying --> Flying: SITL reset (frame_count restarts) → physics reset
  Flying --> Crashed: crash event
  Flying --> Failed: link timeout / SITL exited / physics invalid
  Flying --> Idle: Stop
  Crashed --> Idle
  Failed --> Idle: user acknowledges (SITL stopped, log kept)
```

| Failure | Detection | Response |
|---|---|---|
| SITL crashes or hangs | process exit, or no servo packet for 2 s | session `Failed(firmware_lost)`, physics frozen, log kept, one-click restart |
| Physics goes unstable | every step checks finite values and sane bounds (speed, angular rate, distance) | do not reply with bad data. `Failed(physics_invalid)` with the last good state and the offending force source |
| Browser closes or the gamepad disconnects | no `pilot` message for 0.5 s | the profile sends failsafe RC (throttle below the failsafe threshold). **ArduPilot's own failsafe decides** what happens next, as on a real aircraft |
| Host overloaded | real-time factor < 1 | the flight slows but stays correct (lockstep). Shown in the HUD |
| Invalid or old aircraft file | schema validation, migration chain | rejected whole with path-specific errors, or migrated. Never half loaded |
| Unusable design (thrust below weight, CG outside limits) | `design` warnings | shown before flight, and flying is still allowed. Finding out is the point |
| Crash | physics contact events | `Crashed` with a reason: which contact point, impact speed, attitude, and whether motors were saturated. This is a first answer to [open question 8](06-open-questions.md) |

**Recorder.** Every session writes a JSON Lines log: one line per frame with the PWM in, the RC out, the truth state and events, plus the parameter file and a hash of the aircraft. It is cheap, it is what explains a crash, and it is the input for replay tests.

As built in [#9](https://github.com/LukasReindlGit/drone-simulator/issues/9) (`packages/host/src/session.ts`, `pacing.ts`, `recorder.ts`, `crash.ts`, `sitl-launcher.ts`):

- `Session.fly(flight)` runs one session from `idle` and returns its end state: `idle` (after `stop()`), `crashed` or `failed`. `acknowledge()` takes `crashed` and `failed` back to `idle`. `stop()` also ends `starting`, once the launch returns, and `waiting_for_firmware`. The end state is logged at once, but it is entered (and `onState` told) only after the firmware has stopped and the log has closed. So `idle` always means ready for the next `fly()`. A log that cannot be opened fails the session before the firmware starts. A log that cannot be written to the end turns the result into `failed(host_error)`.
- The firmware comes from a `FirmwareLauncher`: `launch(params, outputs)` returns a `FirmwareInstance` (`link`, `exited`, `stop()`; the type lives next to `FirmwareLink` in `firmware-ardupilot`). `DockerSitlLauncher` writes the parameter file and runs SITL in its image with `docker run` in the foreground, so that the CLI process ends exactly when SITL does (flags from `sitlDockerArgs`, the same as `scripts/sitl.sh`). A missing CLI is `start_failed`. If SIGTERM does not end the container within 15 s, the launcher runs `docker kill <name>` before it kills the CLI. If the host process itself dies, the container is not cleaned up. The launcher has been run only with a stand-in for the Docker CLI so far. The tests use `FakeFirmware`, and `scripts/sitl-session.sh` uses a SITL started by the script, with MAVLink as the exit witness.
- `firmware_lost` is split by how it is detected: `sitl_exited` (the process ended, or its MAVLink connection closed) and `link_timeout` (no frame for the link's timeout while flying). Further failure kinds: `start_failed` (no parameter file for this aircraft, or the launch threw), `no_first_frame` (no frame within 30 s of the start, configurable), `physics_invalid` (a force source or the state went non-finite, a sensor value would have gone out as NaN, or the state left the sanity limits: 150 m/s, 200 rad/s, 20 km from the origin, all configurable) and `host_error` (anything else, so that nothing fails silently). A failure carries the last good state, and `physics_invalid` also names the source.
- Crash thresholds are configurable (`CrashThresholds`); the default is the proposal of section 13. The crash event names the contact point and its kind, the impact speed, the attitude, and the motors at full or off. The contact force already brakes a point within the step in which it touches, so for a point that was above the ground before the step, the impact speed is the larger of its sink rates before and after the step.
- Pacing: `real-time` sleeps until the wall clock reaches the simulation time, against an absolute anchor. Waits under 1 ms are skipped and made up on a later frame. A lag of more than 100 ms moves the anchor instead of catching up. `free-run` never sleeps. Both report the real-time factor about once a second.
- The log: a header line (model hash, optional aircraft file hash, profile, complete parameter set, spawn, pacing), then one `frame` line per answered frame (raw PWM, actuator commands, RC, truth state) and `event` lines (every state change with its crash or failure, firmware restarts, missed frames). The caller chooses where it goes (`openLog`, e.g. `fileLogSink(path)`, which never overwrites). When the file's buffer is full, the loop waits for it to drain. A free-run flight on a slow disk slows down instead of holding the whole log in memory.

## 9. Testability

The structure exists largely so that each layer can be tested without the layers above it:

- **Pure core (`design`, `physics`, `sensors`, migrations).** Plain unit tests with no processes. Examples: a symmetric layout puts the CG on the centerline; free fall matches `g·t²/2`; at the hover throttle, thrust equals weight; at rest the accelerometer reads `-g` on z; every migration fixture loads.
- **Firmware link against a fake SITL.** A test sends real recorded servo packets, including duplicates, gaps and a restart, and checks the replies byte for byte. A second `FirmwareLink` implementation, `FakeFirmware`, drives the physics with fixed outputs and no ArduPilot. This means the interface has two implementations from day one.
- **Closed-loop integration in CI.** Headless SITL in Docker plus the host in free-run mode, with a scripted `PilotSource`: arm, climb to 3 m, hover for 10 s, land, disarm. The test asserts on altitude, attitude and "no crash". Because it runs in free-run mode it finishes in seconds. Lockstep and a fixed step make runs repeatable.
- **Regression flights.** The same script runs against a few reference aircraft in `examples/`. A physics change that turns a flyable reference into an unflyable one fails CI.
- **Replay.** A recorded log can be fed open-loop into a new physics version to see where trajectories diverge.

## 10. Extension points, tested against future additions

The seams are: `SimModel` and physics `ForceSource`s, skeleton templates, `FirmwareProfile`, `FirmwareLink`, `PilotSource`, `Environment`, and the versioned file and protocol. None of them is a plugin system: each is a TypeScript interface with one or two implementations, chosen in code.

| Future addition | Touches | Does not touch |
|---|---|---|
| **Elevons / servos** | `aircraft` (control surfaces in the skeleton template, optional field, no version bump), `design` (servo actuators, surface geometry in `SimModel`), `physics` (control-surface force source; useful only together with a wing-lift model), ArduPilot profile (servo output functions, tailsitter mode with control surfaces instead of motors-only), builder UI, reference geometry for Blender | firmware link, session, transport, recorder, frames |
| **New airframe type**, e.g. a plain quad | a new skeleton template in `design`, a new firmware profile (ArduCopter, or QuadPlane without tailsitter), the template picker in the UI. A plane reuses the same aero bake | file format (the template is just a name), firmware link, transport, Blender addon |
| **Wind and gusts** | `Environment` (wind field NED(t, position)), `sensors` (airspeed), a scenario setting in the UI. Physics already computes aero forces from air-relative velocity with wind = 0, so the force sources stay the same. Optionally `velocity_wind` in the JSON reply so ArduPilot logs ground-truth wind | aircraft file (wind belongs to a *scenario*, not to the aircraft), firmware profile, Blender |
| **A different firmware** (e.g. PX4) | a new `FirmwareLink` (PX4 uses its own MAVLink HIL-sensor protocol instead of JSON) and a new `FirmwareProfile`, `firmware.profile` value in the file, a different SITL container | physics, sensors (`SensorFrame` is firmware-agnostic), design, browser, Blender |
| **Autonomous test missions** | a scripted `PilotSource` (exists for CI), mission upload through the MAVLink client (AUTO mode), a headless "evaluate" command in the session that runs free-run and returns pass/fail. Later: many design variants in a batch | physics, firmware link, file format, Blender |

The rule that keeps this true: **firmware-specific concepts (PWM, channel numbers, parameter names, JSON) live only in `firmware/*`.** The rest of the system speaks in actuator IDs, `PilotInput` and `SensorFrame`. This is also why "differential thrust vs elevons" does not need to be decided now: both are actuator layouts plus a profile.

## 11. Milestone 1 mapped onto the architecture

| Vertical-slice step | Modules |
|---|---|
| 1. See an X-wing tailsitter | `web` viewer, `aircraft` load, `design` expands the `x-wing-tailsitter` template, `gateway` serves it |
| 2. Change span, battery, battery position; CG updates live | `web` builder + `design` mass properties in the browser, `catalog` (3-5 batteries), save via `gateway` |
| 3. Edit the skin in Blender and sync back | `design` → reference glTF, `blender-addon`, file watcher, `web` reloads `skin.glb` |
| 4. Fly: SITL, gamepad, take off, hover, land | `session`, `firmware/ardupilot` (copter-tailsitter profile, JSON link), `physics` (gravity, rotors, quick-bake aero tables, ground contact, simple battery), `bake` (mass + quick aero), `sensors`, gamepad path, MAVLink status |
| 5. Export skin + skeleton + mounts | host export: skin as STL, skeleton and mounts as JSON (plus the reference glTF) in one folder |

"A battery moved too far in step 2 is noticeable in step 4" works because the browser's CG and the physics' mass properties come from the **same** `design` code.

**Deliberately not built for milestone 1:** plugin loading or registries; a generic entity/component system; binary protocol; live Blender link; full CFD bake; wind; more than one firmware link besides the test fake; multi-user, accounts or remote deployment tooling (since #28 there is one shared password for remote access, still no accounts and no deployment; section 4, "Remote access"). Each interface above exists because milestone 1 already has two users of it (real and test, or browser and host). The one exception is `FirmwareProfile`, kept separate because ArduPilot parameter details would otherwise spread through the code.

## 12. Recommended tech stack

| Piece | Choice | Why |
|---|---|---|
| Language | TypeScript in a pnpm monorepo (`packages/aircraft`, `design`, `physics`, `sensors`, `firmware-ardupilot`, `protocol`, `host`, `web`) | The live CG in the browser and the physics must compute mass properties identically. One language makes that one implementation |
| Host runtime | Node.js LTS (`dgram` for UDP, `ws` for WebSocket) | 400 steps/s of a 4-rotor rigid body is far within budget. Lockstep turns GC pauses into slowdown, not error |
| Web | Vite + Three.js. A light UI framework (Svelte suggested; low stakes, pick what the owner likes) | Three.js loads glTF natively. Keeping the physics out of the render library keeps it testable |
| Schema | zod, which also emits JSON Schema | one definition for browser, host and editor support |
| Firmware | ArduPilot **ArduPlane**, a pinned stable release, built into a Docker image | tailsitters are QuadPlane features. Pinning keeps parameter names and behaviour stable |
| MAVLink | a TypeScript MAVLink library; if it proves weak, a small pymavlink sidecar behind the same `session` interface | only status, arming and later missions use it, so it is easy to swap |
| Blender | addon for current Blender LTS, Python, built-in glTF | no extra dependencies |
| Tests | Vitest for packages; CI job with the SITL image for closed-loop flights | |

**Alternatives considered.**

- *Python host:* pymavlink and ArduPilot's own tooling are Python, but this duplicates `design` across two languages.
- *Rust/WASM core:* one fast core for both sides, but a heavier toolchain during the concept phase. The pure `Physics.step` boundary keeps a later port contained if profiling ever asks for it.
- *Physics in the browser:* rejected. It has no UDP, and background tabs get their timers throttled.

## 13. Open questions answered here, and decisions for the owner

Answered or narrowed (see [open questions](06-open-questions.md)):

- **Q4 (where the host runs):** locally, physics and SITL together. Remote works later with no architecture change.
- **Q6 (file format):** section 6.
- **Q7 (Blender sync):** file-based with a watcher. A live link is an optional later step.
- **Q8 (crash):** first answer in section 8. The thresholds need the owner (below).
- **Q1 (tailsitter fit):** narrowed. ArduPilot documents "Copter Motor Only" tailsitters (`Q_TAILSIT_ENABLE = 2`, motors provide control in fixed-wing modes as well). The same page calls flying without control surfaces "usually not recommended". Hover for milestone 1 is not affected. The question still has to be answered before transition work. Since [#36](https://github.com/LukasReindlGit/drone-simulator/issues/36): with the X-tail flaps of #35 and `Q_TAILSIT_ENABLE 2`, unmodified Plane-4.7.3 SITL flies the example from hover to level plane flight and back (`scripts/sitl-transition.sh`), once its CG was moved forward.

**Needs the owner:**

1. **TypeScript for the host instead of Python.** This is the biggest tech choice; the reasons are in section 12.
2. ~~Skin mass entered by hand.~~ Decided: mass and CG are [baked from the mesh](08-aerodynamics-and-mass.md).
3. **Crash definition:** proposal is "a `structure` contact point touches the ground, or a `gear` contact hits faster than 1.5 m/s". Do you want stricter or looser?
4. **Arming and flight modes on gamepad buttons**, sent as RC switch channels, the way a radio does it. Which buttons, and which flight modes on the switch for milestone 1? QHOVER and QLOITER are the obvious ones. Built in [#11](https://github.com/LukasReindlGit/drone-simulator/issues/11) as a proposal, shown in the page: Start arms, Back disarms, X/Y/B select QHOVER/QLOITER/QLAND; keyboard Enter, Backspace, 1/2/3.
5. **Body frame = cruise frame** and **skin modeled lying flat (cruise orientation) in Blender.** This matters to how the owner works in Blender.
6. **Where `.blend` files live:** in the aircraft directory under git (binary, maybe Git LFS) or outside the repo.
7. **Docker on the user's machine.** The UI needs no install, but flying needs Docker for SITL. That is consistent with "no install for the UI", but worth stating openly.
8. **Which ArduPlane release to pin.** Proposed in #3: **Plane-4.7.3**, the current `ArduPlane-stable`. Reasons in [`docker/sitl/README.md`](../docker/sitl/README.md); changing it is a two-line edit in the `Dockerfile`.

## 14. What was verified, and what was not

Checked against ArduPilot's source and docs (master branch and the Plane tailsitter guide, December 2026):

- **JSON backend** (`libraries/SITL/examples/JSON/readme.md`, `SIM_JSON.cpp`, `SIM_JSON.h`):
  - Messages: UDP to port 9002, with replies going to the sender. The servo packet is `magic` (18458 for 16 channels, 29569 for 32), `frame_rate`, `frame_count`, `pwm[]` in µs. It is a raw struct in host byte order.
  - JSON reply format: newline-framed. Only the newest complete message in a read is parsed.
  - Required JSON fields: `timestamp`, `imu.gyro`, `imu.accel_body`, `position`, `velocity`, plus `attitude` or `quaternion` (quaternion wins if both are sent). SITL stops when a required field is missing.
  - Optional JSON fields: `rc.rc_1..rc_12`, `battery.voltage/current`, `airspeed`, `velocity_wind`, `windvane`, `rng_1..6`, `no_time_sync`, `no_lockstep`.
  - Timing: SITL blocks waiting for replies (lockstep by default), and its time follows `timestamp`. A timestamp going backwards is treated as a physics reset. `frame_count` resets when SITL restarts.
  - ~~Default `SIM_RATE_HZ`: 400 for QuadPlane.~~ Corrected below: the SITL default is 1200.
  - RC from the physics backend: consumed by `AP_RCProtocol_FDM`.
- **Tailsitter setup:** `Q_TAILSIT_ENABLE` (1 normally, 2 for copter-motor-only tailsitters); `Q_TAILSIT_MOTMX`; `Q_TAILSIT_ANGLE` and the transition rate parameters; AHRS set up for fixed-wing flight. ArduPilot ships a SITL default parameter file `quadplane-copter_tailsitter.parm`: Quad X frame, `Q_TAILSIT_MOTMX 3`.

**Verified against the pinned release, Plane-4.7.3 ([#3](https://github.com/LukasReindlGit/drone-simulator/issues/3), [`docker/sitl`](../docker/sitl/README.md)).** "Source" means read in that release's code; "smoke test" means seen by `scripts/sitl-smoke.sh` against the real, unmodified SITL container.

- **Command-line flags** (source, `SITL_cmdline.cpp`; used by `scripts/sitl.sh`, smoke test): `--model JSON:<ipv4>` `--defaults <file>` `--wipe` `--serial0 tcp:0` `--speedup 1` `-I0`. The JSON target must be a dotted IPv4 address; SITL does not resolve host names. `--defaults` panics SITL if the file cannot be loaded, and SITL prints `Loaded defaults from <file>` when it can. `--wipe` wipes the EEPROM (`eeprom.bin` in the working directory); the container also starts from an empty tmpfs. SERIAL0 defaults to `tcp:0:wait`, which blocks start-up until a MAVLink client connects, so `--serial0 tcp:0` is required for a headless start.
- **Quaternion component order: w, x, y, z** (source). `SIM_JSON.cpp` copies the four array elements into `Quaternion` `q1..q4`, and ArduPilot's `q1` is the scalar part. The smoke test's level attitude `[1, 0, 0, 0]` is accepted.
- **Re-send interval: about 1.1 s**, not 10 s (source and smoke test). `recv_fdm` waits in 100 ms slices and re-sends the same servo packet once more than 1000 ms have passed; the smoke test measured 1101 ms. The readme's "10 s" is stale.
- **`SIM_RATE_HZ` default: 1200** for the SITL board (source, `SITL.cpp`), and the smoke test saw `frame_rate` 1200 with only `Q_ENABLE 1` set. 400 Hz has to be set explicitly in the firmware profile's parameter file if that is the rate we want.
- **Stepping** (smoke test): `frame_count` starts at 0 and goes up by exactly 1 per accepted reply; 400 lockstep steps with a minimal reply (`timestamp`, `imu.gyro`, `imu.accel_body`, `position`, `velocity`, `quaternion`) took well under a second in free-run. The first packets after start carry PWM 0 on every channel (outputs not initialised yet), so the firmware link must read 0 as "no output", not as a pulse width.
- **Output start-up and lost replies** (`link-sitl.test.ts`, run by `scripts/sitl-smoke.sh`, [#4](https://github.com/LukasReindlGit/drone-simulator/issues/4)): with `smoke.parm`, PWM stays 0 on every channel until about frame 6080, i.e. about 5 s of simulated time. Then SERVO1, 2, 4 = 1500, SERVO3 = 1100, SERVO5..8 = 1000 µs (disarmed). When one reply is lost, SITL re-sends the frame after about 1.1 s, the link answers it with the previous reply, and SITL moves on to the next frame with no gap. Real packets for the unit tests are recorded with `packages/firmware-ardupilot/scripts/record-servo-packets.mjs`.

**Verified by the closed-loop hover ([#6](https://github.com/LukasReindlGit/drone-simulator/issues/6), `scripts/sitl-hover.sh`, `packages/host/src/hover-sitl.test.ts`)** against the same unmodified SITL container, with `docker/sitl/params/copter-tailsitter.parm`:

- **JSON `rc` input:** SITL takes `rc_1`…`rc_6` from the JSON reply with no extra parameters. Arming, mode and throttle all came through.
- **Arm/disarm switch:** `RC6_OPTION 153` (`RC_Channel::AUX_FUNC::ARMDISARM`, read in source) arms and disarms on the switch ("Throttle armed" / "Throttle disarmed").
- **Motor outputs:** `SERVO5..8_FUNCTION 33..36` drive motor1..4. The output map scales 1000..2000 µs (`Q_M_PWM_MIN/MAX`) to the command 0..1.
- **Motor numbering and spin directions** of a quad X copter tailsitter (`Q_FRAME_CLASS 1`, `Q_FRAME_TYPE 1`, `Q_TAILSIT_ENABLE 2`) in our body frame:
  - Source: ArduPlane runs the VTOL controllers on an AHRS view rotated by `ROTATION_PITCH_90`. So the copter frame is x = body +z (belly), y = body +y, z = body −x. Motor1 is front right CCW, motor2 back left CCW, motor3 front left CW, motor4 back right CW (`AP_MotorsMatrix`, quad X), and CCW seen from above is `spin` +1 about the thrust axis body +x.
  - SITL: with that layout the aircraft hovers upright within 0.3° and holds its heading within 0.5°. Pitch-forward, roll-right and yaw-right stick pulses lean or turn it the commanded way, on the commanded axis only.
  - This was checked in flight, not with `MAV_CMD_DO_MOTOR_TEST`. A swapped motor or a reversed spin flips the sign of at least one axis, which the hover and the stick checks would show.
- **Arming needs EKF3 on GPS.** Plane-4.7.3 refuses to arm ("AHRS: not using configured AHRS type") until EKF3 uses GPS. That happened at about 50 s of simulation time in every run.
- **Free-run speed:** lockstep alone does not stop SITL from pacing itself to real time. With `--speedup 1` a run went at 1.0× real time; with `--speedup 100` it went at about 10× (one CPU for SITL), so a 100 s flight takes about 10 s.
- **Altitude hold after a fast climb:** centring the throttle stick at 1.15 m/s in QHOVER overshot the height by 0.8 m. This is the firmware's jerk-limited stop. The scripted pilot eases the stick back over the last 1.5 m. Even then the height rises about 0.3 m after the stick is centred, as the firmware's altitude hold settles.
- **SITL killed mid-flight ([#9](https://github.com/LukasReindlGit/drone-simulator/issues/9), `scripts/sitl-session.sh`, `packages/host/src/session-sitl.test.ts`):** the session flew the compiled example up to the hover on the same SITL container. The script then killed the container (`docker kill`, SIGKILL) 2 s into the hover. In one run the kill was requested at 67.73 s of simulation time at 3.30 m. The session went `starting → waiting_for_firmware → flying → failed(sitl_exited)`, because the operating system closed the dead SITL's MAVLink TCP connection. Its last good state was at 68.56 s, still at 3.31 m. It had answered 82 274 frames in 8.1 s of wall time (free-run, real-time factor 9.1), and the flight log ended with the failure. A container that shares SITL's network namespace keeps running after SITL is killed.
- **The compiled example with derived parameters ([#27](https://github.com/LukasReindlGit/drone-simulator/issues/27)):** the same test, with the same assertions, flies the 1.1 kg example compiled from `examples/x-wing-tailsitter/aircraft.yaml`, with `Q_M_SPIN_MIN 0.098`, `Q_M_THST_HOVER 0.296` and rate gains 1.17× (roll, pitch) and 2.4× (yaw) the defaults. In one run it held 3.00–3.31 m and 0.2–0.3° of tilt in the hover, with heading inside 0.1°. All three stick checks passed and it landed with no crash. The horizontal drift was 17 m, the known QHOVER lean ([#24](https://github.com/LukasReindlGit/drone-simulator/issues/24)).
- **The long-body double-X tailsitter ([#34](https://github.com/LukasReindlGit/drone-simulator/issues/34)):** the same test, with the same assertions, flies the 1.0 kg example compiled from `examples/x-tail-tailsitter/aircraft.yaml`, motors at the tips of the tail X, with `Q_M_SPIN_MIN 0.089`, `Q_M_THST_HOVER 0.254` and rate gains 1.85× (roll, pitch: the long body's inertia about those axes) and 0.97× (yaw) the defaults. In one run it held 3.00–3.30 m and 0.2–0.3° of tilt in the hover, with heading inside 0.1°. All three stick checks moved it the right way on their own axis (pitch: nose 0.127 north, roll: 0.106 east, yaw: 13.5° clockwise), so the template's motor numbers and spin directions are right; it landed with no crash. Drift 17 m, as before.
- **With aerodynamics ([#15](https://github.com/LukasReindlGit/drone-simulator/issues/15)):** the same test, with the same assertions, flies the same example with its current quick bake (`quick:xfoil6.99+avl3.52:strips-2`) and the prop wash over the tail X (25.4 cm² per rotor). In one run it held 3.00–3.33 m and 0.2–0.3° of tilt in the hover; the stick checks moved it the right way on their own axis (pitch: nose 0.129 north, roll: 0.108 east, yaw: 13.0°), and it landed with no crash. The largest horizontal drift was 3.0 m instead of 17 m; why the aerodynamics reduce the QHOVER drift was not investigated.
- **With the X-tail flaps ([#35](https://github.com/LukasReindlGit/drone-simulator/issues/35)):** the same test, with the same assertions, flies the example with four flap servos (20 g more, `Q_M_THST_HOVER 0.262`) and the flap mixing on SERVO1..4; the rate gains now count the flaps' torque too (roll, pitch 1.80×, yaw 0.58× the defaults). In one run it held 3.00–3.32 m and 0.2° of tilt in the hover, heading within 0.6° there; the stick checks moved it the right way on their own axis (pitch: nose 0.129 north, roll: 0.108 east, yaw: 13.2°), it landed with no crash, and the largest horizontal drift was 3.1 m. The largest flap deflection over the whole flight was 4.3°. In the flown browser test (`scripts/fly-e2e.sh`) the flaps moved at most 0.9° while it flew 6 m away, and 1.8° while D and then A (yaw) were held in the side view: in the hover the motors do most of the work, so the flaps' movement is real but too small to see from the side camera.
- **Flying with the keyboard ([#22](https://github.com/LukasReindlGit/drone-simulator/issues/22), `scripts/fly-e2e.sh`, `packages/host/src/fly-e2e.test.ts`):** `scripts/fly.sh` started SITL and the host. A headless Chromium flew the page with key events only, and the test asserted on what the page received. In one run: the firmware's pre-arm checks passed (SYS_STATUS) at 49.7 s of simulation time, reached in free-run, and the host switched to real time there. `Enter` armed it. `W` to throttle 0.75 climbed to 3 m, and after `Space` (hold height) the climb stopped at 4.2 m: the firmware's jerk-limited stop from a fast climb, seen in #6 too. `2` selected QLOITER, `↑` flew it 6 m north, and the firmware braked when the key was let go, stopping 8.8 m from the pad. With `S` to throttle 0.33 it sank, touched down 8.9 m from the pad without a crash, and `Backspace` disarmed it. `R` restarted SITL and the host, and the page was back on the pad within seconds. Throttle right down (0.19) in an earlier run descended at about 2 m/s and ended as a crash (gear at 1.95 m/s): the README says to ease the throttle or use QLAND.

**Verified by the quick aero bake ([#14](https://github.com/LukasReindlGit/drone-simulator/issues/14), `scripts/aero-bake.sh`, `packages/bake/src/quick-solvers.test.ts`)** with XFOIL 6.99 and AVL 3.52 built from source in `docker/aero`:

- **XFOIL 6.99 with current gfortran crashes when it appends to a polar file** ("Sequential READ or WRITE not allowed after EOF marker"). The bake accumulates without a save file and writes the polar once with `PWRT`.
- **AVL's per-surface CL and CD are in stability axes, CY in body axes.** For a lone fin at β = 10°, AVL's CD came out as −CX (−0.0452), and for a flat wing at α = 4°, β = 3° the surfaces' forces, turned by α, sum to AVL's CX, CY, CZ. Both are kept as fixtures in `packages/bake/fixtures`.
- **The example bakes in about 17 s** (5 airspeeds × 15 sideslips × 61 angles of attack, 10 XFOIL runs, 3 AVL runs). Its tables are symmetric in β and in α to machine precision, CL rises through zero at every airspeed, and CD is positive everywhere. A second bake with the same inputs is read back from `baked/` by its hash.

**Not verified. Check in the first week of milestone 1:**

- The servo output function numbers for elevons.
- ~~Throttle failsafe behaviour in Q modes.~~ Verified in [#11](https://github.com/LukasReindlGit/drone-simulator/issues/11) (`scripts/sitl-gamepad.sh`, `packages/host/src/gamepad-sitl.test.ts`): the page with a mocked gamepad flew the example up to a hover on Plane-4.7.3 SITL. The pilot link was then lost (once by unplugging the gamepad in QHOVER, once by closing the browser in QLOITER, selected on a button). The host sent failsafe RC (throttle 900 µs, `THR_FAILSAFE 1`, `THR_FS_VALUE 950`) 0.5 s later. The firmware reported "Throttle failsafe on", "RC Short Failsafe: switched to QLand" and later "RC Long Failsafe On: switched to QLand", landed 7 s of simulation time after the loss from 3.3 m, and disarmed. No crash.
- Why the hovering tailsitter leans a steady 0.2–0.3° in QHOVER, which makes it drift several metres. Not Earth rotation: adding it to the gyro changed nothing.
- Whether SITL runs are bit-for-bit repeatable (sensor noise seeds). Seen in #6: not across container starts. The outputs went live at 3.97 s of simulation time in some runs and 5.07 s in others, and arming moved with them, so flight results differ in the last digits.
- PX4's simulator protocol, written from memory.
- The maturity of TypeScript MAVLink libraries.
