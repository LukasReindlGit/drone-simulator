// Flying in the browser (#22): the host behind scripts/fly.sh. One flight of the example
// tailsitter on a SITL that the script started, the gateway serving the web app, the firmware's
// MAVLink status wired to the HUD. A reset (the browser's `reset` message) ends this host with
// `RESET_EXIT_CODE`; the script then starts SITL and the host afresh, so every flight begins on the
// pad with a wiped firmware (docs/07-architecture.md section 4, "Parameters").
//
// The firmware needs about 50 s of simulation time after its start before it will arm (EKF3 waits
// for GPS: hover-sitl.test.ts). Nothing flies in that time, so the host runs it in free-run and
// switches to real time once the firmware's pre-arm checks pass (`StartupPacing`).

import type { SimModel, Skeleton } from "@drone-sim/design";
import { COPTER_TAILSITTER, type FirmwareStatus } from "@drone-sim/firmware-ardupilot";
import type { AeroInfo } from "@drone-sim/protocol";
import { tailsitterSpawn } from "./example-aircraft.js";
import { describeAircraft, Gateway, type RemoteAccess } from "./gateway.js";
import type { PacingMode } from "./pacing.js";
import type { LogSink } from "./recorder.js";
import { type FirmwareLauncher, Session, type SessionState } from "./session.js";

/** The exit code that asks scripts/fly.sh for a fresh SITL and host: EX_TEMPFAIL of sysexits.h. */
export const RESET_EXIT_CODE = 75;

/**
 * Real time from this simulation time on, even if the firmware never reports its pre-arm checks
 * passing, s: about twice the 50 s the firmware needs, so a slow start still gets its free-run.
 */
export const STARTUP_LIMIT_S = 120;

/**
 * Free-run until the firmware could fly, then real time for good: once its pre-arm checks pass,
 * once it is armed (whatever the checks said), or at `limitS` of simulation time.
 */
export class StartupPacing {
  private realTime = false;

  constructor(private readonly limitS = STARTUP_LIMIT_S) {}

  mode(
    status: { armed: boolean | null; readyToArm: boolean | null } | undefined,
    simTimeS: number,
  ): PacingMode {
    if (status?.readyToArm === true || status?.armed === true || simTimeS >= this.limitS) {
      this.realTime = true;
    }
    return this.realTime ? "real-time" : "free-run";
  }
}

export interface FlyHostOptions {
  staticDir: string;
  /** Address the gateway listens on: 0.0.0.0 inside the container, which publishes it on 127.0.0.1. */
  host: string;
  port: number;
  name: string;
  skeleton: Skeleton;
  model: SimModel;
  /** The aero bake the model was compiled with (#15), shown in the browser. */
  aero?: AeroInfo;
  launcher: FirmwareLauncher;
  /** The firmware's MAVLink status now; undefined while none is connected. */
  firmwareStatus: () => FirmwareStatus | undefined;
  openLog: () => LogSink;
  /** How often the firmware status is polled, wall-clock ms. Default 100. */
  statusIntervalMs?: number;
  /** Progress lines for the terminal. Default: none. */
  log?: (line: string) => void;
  /** URL path prefix, e.g. `/sim/` behind a reverse proxy. Default `/`. */
  basePath?: string;
  /** Remote mode (#28): login, origin check, one browser at a time. */
  remote?: RemoteAccess;
}

/** How the host ended: the browser asked for a reset, or the host was stopped. */
export type FlyEnd = "reset" | "stop";

export class FlyHost {
  readonly gateway: Gateway;
  readonly session: Session;
  private readonly pacing = new StartupPacing();
  private pacingNow: PacingMode = "free-run";
  private flight: Promise<SessionState> | undefined;
  private timer: NodeJS.Timeout | undefined;
  private endRequested: ((end: FlyEnd) => void) | undefined;
  private readonly endRequest: Promise<FlyEnd>;

  constructor(private readonly o: FlyHostOptions) {
    this.endRequest = new Promise((resolve) => {
      this.endRequested = resolve;
    });
    this.gateway = new Gateway({
      staticDir: o.staticDir,
      host: o.host,
      port: o.port,
      realTimeFactor: () => this.session.realTimeFactor,
      onReset: () => this.end("reset"),
      onProtocolError: (e) => o.log?.(`fly: dropped a bad message from a browser: ${e.message}`),
      onSecurityEvent: (line) => o.log?.(`fly: ${line}`),
      ...(o.basePath === undefined ? {} : { basePath: o.basePath }),
      ...(o.remote === undefined ? {} : { remote: o.remote }),
    });
    this.session = new Session({
      profile: COPTER_TAILSITTER,
      launcher: o.launcher,
      pacing: "free-run",
      openLog: o.openLog,
      onState: (state) => {
        this.gateway.onState(state);
        const detail =
          state.kind === "crashed"
            ? `: ${state.crash.reason}`
            : state.kind === "failed"
              ? `: ${state.failure.kind}: ${state.failure.message}`
              : "";
        o.log?.(`fly: session ${state.kind}${detail}`);
      },
      onFrame: this.gateway.onFrame,
    });
  }

  /** Starts the gateway and the flight; returns where the gateway listens. */
  async start(): Promise<{ port: number }> {
    this.gateway.setAircraft(
      describeAircraft(this.o.name, this.o.skeleton, this.o.model, this.o.aero),
    );
    const { port } = await this.gateway.start();
    this.flight = this.session.fly({
      model: this.o.model,
      spawn: tailsitterSpawn(this.o.model),
      pilot: this.gateway.pilotSource,
    });
    this.timer = setInterval(() => this.poll(), this.o.statusIntervalMs ?? 100);
    return { port };
  }

  /** Asks the host to end; `done()` resolves once it has. */
  end(how: FlyEnd): void {
    this.endRequested?.(how);
  }

  /**
   * Waits for a reset or `end("stop")`, then stops the flight (firmware and log included) and the
   * gateway. A flight that crashed or failed stays on screen until then.
   */
  async done(): Promise<FlyEnd> {
    const how = await this.endRequest;
    clearInterval(this.timer);
    this.session.stop();
    await this.flight;
    await this.gateway.close();
    return how;
  }

  private poll(): void {
    const s = this.o.firmwareStatus();
    const connected = s?.connected === true;
    this.gateway.setFirmwareStatus({
      armed: connected ? (s?.armed ?? null) : null,
      mode: connected ? (s?.mode ?? null) : null,
      readyToArm: connected ? (s?.readyToArm ?? null) : null,
      ...(s?.texts.at(-1) === undefined ? {} : { text: s.texts.at(-1) as string }),
    });
    const truth = this.session.truth;
    if (this.session.state.kind === "flying" && truth !== undefined) {
      const mode = this.pacing.mode(
        connected ? { armed: s?.armed ?? null, readyToArm: s?.readyToArm ?? null } : undefined,
        truth.timeS,
      );
      if (mode !== this.pacingNow) {
        this.pacingNow = mode;
        this.o.log?.(`fly: ${mode} from ${truth.timeS.toFixed(1)} s of simulation time`);
      }
      this.session.setPacing(mode);
    }
  }
}
