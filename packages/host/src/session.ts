// The session (docs/07-architecture.md sections 4 and 8): starts a flight, runs the lockstep loop,
// paces it, records it, and lands every failure in a named state.
//
//   idle → starting → waiting_for_firmware → flying → idle (stop)
//                                               ├──→ crashed → idle (acknowledge)
//   starting, waiting_for_firmware, flying ─────┴──→ failed  → idle (acknowledge)
//
// The firmware's process and its link come from a `FirmwareLauncher`, so the same state machine
// runs SITL in Docker, a SITL started by a script, or `FakeFirmware` in the tests.
import type { SimModel } from "@drone-sim/design";
import {
  type FirmwareExit,
  type FirmwareFrame,
  type FirmwareInstance,
  type FirmwareProfile,
  type LinkEvent,
  NonFiniteValueError,
  type OutputMap,
  type ParamSet,
} from "@drone-sim/firmware-ardupilot";
import {
  type Environment,
  type InitialState,
  type Physics,
  PhysicsInvalidError,
  RigidBodyPhysics,
  STANDARD_ENVIRONMENT,
  type TruthState,
} from "@drone-sim/physics";
import { toSensorFrame } from "@drone-sim/sensors";
import {
  type CrashEvent,
  type CrashThresholds,
  DEFAULT_CRASH_THRESHOLDS,
  detectCrash,
} from "./crash.js";
import { type Clock, Pacer, type PacingMode, SYSTEM_CLOCK } from "./pacing.js";
import type { PilotSource } from "./pilot.js";
import { FlightRecorder, type LogSink, sha256Hex } from "./recorder.js";

/**
 * Why a session failed (section 8). The architecture's `firmware_lost` is split by how it was
 * detected: `sitl_exited` (the process ended) and `link_timeout` (no frame for the link's timeout,
 * 2 s by default: SITL hangs, or is gone without the process exit being seen).
 * - `start_failed`: the parameter file could not be made, or the firmware did not start.
 * - `no_first_frame`: the firmware started but sent no frame within `firstFrameTimeoutMs`.
 * - `physics_invalid`: a force source or the state went non-finite, the state left the sanity
 *   limits, or a sensor value would have reached the firmware as NaN. Nothing bad was sent.
 * - `host_error`: anything else that went wrong in the host. Named, so nothing fails silently.
 */
export type FailureKind =
  | "start_failed"
  | "no_first_frame"
  | "sitl_exited"
  | "link_timeout"
  | "physics_invalid"
  | "host_error";

export interface SessionFailure {
  kind: FailureKind;
  message: string;
  /** The last state that passed every check (physics frozen there), if the physics ran at all. */
  lastGood?: TruthState;
  /** `physics_invalid`: the force source or check that failed. */
  source?: string;
  /** `sitl_exited`: how the process ended. */
  exit?: FirmwareExit;
}

export type SessionState =
  | { kind: "idle" }
  | { kind: "starting" }
  | { kind: "waiting_for_firmware" }
  | { kind: "flying" }
  | { kind: "crashed"; crash: CrashEvent }
  | { kind: "failed"; failure: SessionFailure };

/** Starts a firmware with a parameter set (section 4, "Parameters"). */
export interface FirmwareLauncher {
  launch(params: ParamSet, outputs: OutputMap): Promise<FirmwareInstance>;
}

/**
 * Bounds of a sane state, checked after every step (section 8, "Physics goes unstable"). Not
 * physics: far beyond what the aircraft of this project can reach, so only a diverging
 * integration crosses them, and the session stops before the firmware sees such a state.
 */
export interface SanityLimits {
  /** CG speed, m/s. */
  maxSpeedMps: number;
  /** Magnitude of the body rate, rad/s (200 rad/s ≈ 32 revolutions per second). */
  maxAngularRateRadS: number;
  /** Distance of the CG from the world origin, m. */
  maxDistanceM: number;
}

export const DEFAULT_SANITY_LIMITS: Readonly<SanityLimits> = {
  maxSpeedMps: 150,
  maxAngularRateRadS: 200,
  maxDistanceM: 20_000,
};

/** Which sanity limit the state breaks, or undefined. */
export function checkSanity(t: TruthState, limits: Readonly<SanityLimits>): string | undefined {
  const speed = Math.hypot(...t.velocityNed);
  if (speed > limits.maxSpeedMps) {
    return `speed ${speed.toFixed(1)} m/s above ${limits.maxSpeedMps} m/s`;
  }
  const rate = Math.hypot(...t.angularRateFrd);
  if (rate > limits.maxAngularRateRadS) {
    return `angular rate ${rate.toFixed(1)} rad/s above ${limits.maxAngularRateRadS} rad/s`;
  }
  const distance = Math.hypot(...t.positionNed);
  if (distance > limits.maxDistanceM) {
    return `distance ${distance.toFixed(0)} m from the origin above ${limits.maxDistanceM} m`;
  }
  return undefined;
}

/**
 * How long to wait for the first frame after the firmware started, ms. SITL in Docker sends its
 * first servo packet within a few seconds of the container starting; this leaves room for a slow,
 * busy machine.
 */
export const DEFAULT_FIRST_FRAME_TIMEOUT_MS = 30_000;

export interface SessionOptions {
  profile: FirmwareProfile;
  launcher: FirmwareLauncher;
  pacing: PacingMode;
  /** Opens the flight log of one session (one `fly()`). */
  openLog: () => LogSink;
  env?: Environment;
  clock?: Clock;
  firstFrameTimeoutMs?: number;
  crashThresholds?: Readonly<CrashThresholds>;
  sanityLimits?: Readonly<SanityLimits>;
  /** Builds the physics for a model. Default `RigidBodyPhysics`. */
  physics?: (model: SimModel) => Physics;
  /** Called on every state change, after the state is set. */
  onState?: (state: SessionState) => void;
  /** Called after every answered frame. */
  onFrame?: (truth: TruthState, frame: FirmwareFrame) => void;
}

/** What to fly. */
export interface Flight {
  model: SimModel;
  /** Where the physics starts, and restarts when the firmware restarts. */
  spawn: InitialState;
  pilot: PilotSource;
  /** SHA-256 of the aircraft file (`sha256Hex`), for the log. */
  aircraftHash?: string;
}

type Interrupt = { kind: "stop" } | { kind: "exited"; exit: FirmwareExit };

export class Session {
  state: SessionState = { kind: "idle" };
  /** The newest truth state that passed every check. */
  truth: TruthState | undefined;
  /** Frames answered in the current or last session. */
  frames = 0;
  /** Firmware restarts in the current or last session. */
  resets = 0;
  /** Simulation seconds per wall-clock second, measured about once a second while flying. */
  realTimeFactor: number | undefined;

  private readonly env: Environment;
  private recorder: FlightRecorder | undefined;
  /** Set by `stop()` or by the firmware's exit; handled before the next frame. */
  private interrupt: Interrupt | undefined;
  /** Wakes a loop waiting for a frame when an interrupt arrives. */
  private wake: ((i: Interrupt) => void) | undefined;
  /** Counts sessions, so that a late firmware exit cannot interrupt a later session. */
  private generation = 0;

  /** The pacing mode: `SessionOptions.pacing` until `setPacing` changes it. */
  private pacing: PacingMode;
  /** The pacer of the running flight, if one runs. */
  private pacer: Pacer | undefined;

  constructor(private readonly o: SessionOptions) {
    this.env = o.env ?? STANDARD_ENVIRONMENT;
    this.pacing = o.pacing;
  }

  /**
   * Changes the pacing, also of a flight that is running (logged as a `pacing` event). Used to
   * race through the firmware's start-up in free-run and fly in real time (#22).
   */
  setPacing(mode: PacingMode): void {
    if (mode === this.pacing) return;
    this.pacing = mode;
    this.pacer?.setMode(mode, this.simTimeS());
    this.recorder?.event(this.simTimeS(), "pacing", { mode });
  }

  /**
   * Flies one session from idle until it is stopped, crashes or fails, and returns that state
   * (`idle`, `crashed` or `failed`). The firmware is stopped and the log closed before it returns.
   */
  async fly(flight: Flight): Promise<SessionState> {
    if (this.state.kind !== "idle") {
      throw new Error(`fly() needs the idle state, not ${this.state.kind}`);
    }
    this.frames = 0;
    this.resets = 0;
    this.truth = undefined;
    this.realTimeFactor = undefined;
    this.interrupt = undefined;
    const generation = ++this.generation;
    let sink: LogSink;
    try {
      sink = this.o.openLog();
    } catch (e) {
      const failed: SessionState = {
        kind: "failed",
        failure: {
          kind: "start_failed",
          message: `the flight log could not be opened: ${messageOf(e)}`,
        },
      };
      this.state = failed;
      this.o.onState?.(failed);
      return failed;
    }
    const recorder = new FlightRecorder(sink);
    this.recorder = recorder;
    const started: { instance?: FirmwareInstance } = {};
    let end: SessionState;
    try {
      end = await this.attempt(flight, generation, started);
    } catch (e) {
      end = this.fail({ kind: "host_error", message: messageOf(e) }, this.truth);
    }
    // Tear down before the end state becomes visible: `idle` means ready for the next fly().
    this.wake = undefined;
    // Later events (our own stop of the firmware) belong to no session.
    this.generation++;
    try {
      await started.instance?.stop();
    } catch (e) {
      recorder.event(this.simTimeS(), "firmware_stop_failed", { message: messageOf(e) });
    }
    try {
      await recorder.close();
    } catch (e) {
      // A flight without its log cannot be explained afterwards: that is a failure too.
      if (end.kind !== "failed") {
        end = {
          kind: "failed",
          failure: {
            kind: "host_error",
            message: `the flight log could not be written: ${messageOf(e)}`,
            ...(this.truth === undefined ? {} : { lastGood: this.truth }),
          },
        };
      }
    }
    this.recorder = undefined;
    this.pacer = undefined;
    this.state = end;
    this.o.onState?.(end);
    return end;
  }

  /** Starts the firmware and flies until the end state, which is logged but not yet entered. */
  private async attempt(
    flight: Flight,
    generation: number,
    started: { instance?: FirmwareInstance },
  ): Promise<SessionState> {
    // The header comes first, with the complete parameter set if the profile could make one.
    let params: ParamSet | undefined;
    let paramsError: unknown;
    try {
      params = this.o.profile.params(flight.model);
    } catch (e) {
      paramsError = e;
    }
    this.writeHeader(flight, params);
    this.enter({ kind: "starting" });
    if (params === undefined) {
      return this.fail({ kind: "start_failed", message: messageOf(paramsError) });
    }
    let physics: Physics;
    let instance: FirmwareInstance;
    try {
      const outputs = this.o.profile.outputs(flight.model);
      physics = this.o.physics?.(flight.model) ?? new RigidBodyPhysics(flight.model);
      instance = await this.o.launcher.launch(params, outputs);
      started.instance = instance;
    } catch (e) {
      if (this.interrupt?.kind === "stop") return this.ended({ kind: "idle" });
      return this.fail({ kind: "start_failed", message: messageOf(e) });
    }
    // Stopped while the firmware was starting: no need to wait for its first frame.
    if (this.interrupt?.kind === "stop") return this.ended({ kind: "idle" });
    instance.exited.then((exit) => {
      if (generation === this.generation) this.raise({ kind: "exited", exit });
    });
    return await this.run(flight, instance, physics);
  }

  /** Ends the session: from `starting`, `waiting_for_firmware` or `flying` to `idle`. */
  stop(): void {
    const k = this.state.kind;
    if (k === "starting" || k === "waiting_for_firmware" || k === "flying") {
      this.raise({ kind: "stop" });
    }
  }

  /** The user has seen the crash or failure: back to `idle`. */
  acknowledge(): void {
    if (this.state.kind !== "crashed" && this.state.kind !== "failed") {
      throw new Error(`acknowledge() needs crashed or failed, not ${this.state.kind}`);
    }
    this.enter({ kind: "idle" });
  }

  private raise(i: Interrupt): void {
    this.interrupt ??= i;
    this.wake?.(this.interrupt);
  }

  private async run(
    flight: Flight,
    instance: FirmwareInstance,
    physics: Physics,
  ): Promise<SessionState> {
    const { link } = instance;
    const env = this.env;
    const limits = this.o.sanityLimits ?? DEFAULT_SANITY_LIMITS;
    const thresholds = this.o.crashThresholds ?? DEFAULT_CRASH_THRESHOLDS;
    const firstFrameTimeoutMs = this.o.firstFrameTimeoutMs ?? DEFAULT_FIRST_FRAME_TIMEOUT_MS;
    const pacer = new Pacer(this.pacing, this.o.clock ?? SYSTEM_CLOCK);
    this.pacer = pacer;
    let truth = physics.reset(flight.spawn, env);
    this.truth = truth;
    let waitedMs = 0;
    this.enter({ kind: "waiting_for_firmware" });

    for (;;) {
      const x = await this.next(link.nextFrame());
      if (x.kind === "stop") return this.ended({ kind: "idle" });
      if (x.kind === "exited") {
        return this.fail(
          {
            kind: "sitl_exited",
            message: `the firmware exited: ${x.exit.detail}`,
            exit: x.exit,
          },
          this.state.kind === "flying" ? truth : undefined,
        );
      }
      if (x.kind === "timeout") {
        if (this.state.kind === "flying") {
          return this.fail(
            { kind: "link_timeout", message: `no frame from the firmware for ${x.waitedMs} ms` },
            truth,
          );
        }
        waitedMs += x.waitedMs;
        if (waitedMs >= firstFrameTimeoutMs) {
          return this.fail({
            kind: "no_first_frame",
            message: `no frame from the firmware within ${waitedMs} ms of starting it`,
          });
        }
        continue;
      }
      if (x.kind === "reset") {
        truth = physics.reset(flight.spawn, env);
        this.truth = truth;
        this.resets++;
        this.recorder?.event(truth.timeS, "firmware_reset", {
          previousFrameCount: x.previousFrameCount,
          frameCount: x.frameCount,
        });
        pacer.anchor(truth.timeS);
        continue;
      }

      if (this.state.kind !== "flying") {
        this.enter({ kind: "flying" });
        pacer.anchor(truth.timeS);
      }
      if (x.missedFrames > 0) {
        this.recorder?.event(truth.timeS, "frames_missed", {
          missed: x.missedFrames,
          frameCount: x.frameCount,
        });
      }
      let next: TruthState;
      try {
        next = physics.step(x.dtS, x.actuators, env);
      } catch (e) {
        if (!(e instanceof PhysicsInvalidError)) throw e;
        return this.fail(
          {
            kind: "physics_invalid",
            message: e.message,
            ...(e.source === undefined ? {} : { source: e.source }),
          },
          truth,
        );
      }
      const insane = checkSanity(next, limits);
      if (insane !== undefined) {
        return this.fail(
          { kind: "physics_invalid", message: insane, source: "sanity limits" },
          truth,
        );
      }
      const rc = this.o.profile.rc(flight.pilot.latest(next.timeS));
      try {
        link.reply(toSensorFrame(next, env), rc);
      } catch (e) {
        if (!(e instanceof NonFiniteValueError)) throw e;
        return this.fail(
          { kind: "physics_invalid", message: e.message, source: `sensors (${e.path})` },
          truth,
        );
      }
      const before = truth;
      truth = next;
      this.truth = truth;
      this.frames++;
      this.recorder?.frame({
        t: truth.timeS,
        frameCount: x.frameCount,
        raw: x.raw,
        actuators: x.actuators,
        rc,
        truth,
      });
      this.o.onFrame?.(truth, x);
      const full = this.recorder?.backpressure();
      if (full !== undefined) await full;
      const crash = detectCrash(flight.model, truth, x.actuators, thresholds, before);
      if (crash !== undefined) {
        return this.ended({ kind: "crashed", crash });
      }
      await pacer.pace(truth.timeS);
      this.realTimeFactor = pacer.realTimeFactor;
    }
  }

  /** The next frame or link event, or an interrupt (stop, firmware exit) if one comes first. */
  private next(
    frame: Promise<FirmwareFrame | LinkEvent>,
  ): Promise<FirmwareFrame | LinkEvent | Interrupt> {
    // Stopping the firmware closes the link, which rejects a pending nextFrame(): not an error then.
    frame.catch(() => {});
    if (this.interrupt !== undefined) return Promise.resolve(this.interrupt);
    return new Promise((resolve, reject) => {
      this.wake = resolve;
      frame.then(resolve, reject);
    }).finally(() => {
      this.wake = undefined;
    }) as Promise<FirmwareFrame | LinkEvent | Interrupt>;
  }

  private fail(failure: SessionFailure, lastGood?: TruthState): SessionState {
    const f = lastGood === undefined ? failure : { ...failure, lastGood };
    return this.ended({ kind: "failed", failure: f });
  }

  /** Enters a state while the session runs: logged and announced at once. */
  private enter(state: SessionState): void {
    this.state = state;
    this.logState(state);
    this.o.onState?.(state);
  }

  /**
   * The end state of a session: logged now, entered by `fly()` once the firmware is stopped and
   * the log closed.
   */
  private ended(state: SessionState): SessionState {
    this.logState(state);
    return state;
  }

  private logState(state: SessionState): void {
    const { kind, ...detail } = state;
    this.recorder?.event(this.simTimeS(), "state", { state: kind, ...detail });
  }

  /** Simulation time of the newest good state, s; 0 before the physics ran. */
  private simTimeS(): number {
    return this.truth?.timeS ?? 0;
  }

  private writeHeader(flight: Flight, params: ParamSet | undefined): void {
    this.recorder?.header({
      startedAt: new Date().toISOString(),
      modelHash: sha256Hex(JSON.stringify(flight.model)),
      ...(flight.aircraftHash === undefined ? {} : { aircraftHash: flight.aircraftHash }),
      profile: this.o.profile.name,
      params: params === undefined ? {} : Object.fromEntries(params),
      spawn: flight.spawn,
      pacing: this.pacing,
    });
  }
}

function messageOf(e: unknown): string {
  return e instanceof Error ? e.message : String(e);
}
