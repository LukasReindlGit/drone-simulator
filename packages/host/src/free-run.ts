// The flight loop in free-run pacing (docs/07-architecture.md section 4): step the physics for every
// firmware frame and answer at once, no sleeping. The minimal loop the headless closed-loop hover
// test uses; the session (session.ts, #9) adds the state machine, pacing, crash events and the log.
import type { FirmwareFrame, FirmwareLink, RcChannels } from "@drone-sim/firmware-ardupilot";
import type { Environment, InitialState, Physics, TruthState } from "@drone-sim/physics";
import type { PilotInput } from "@drone-sim/protocol";
import { toSensorFrame } from "@drone-sim/sensors";
import type { PilotSource } from "./pilot.js";

export interface FreeRunOptions {
  link: FirmwareLink;
  physics: Physics;
  env: Environment;
  /** Where the physics starts, and restarts when the firmware restarts. */
  spawn: InitialState;
  pilot: PilotSource;
  /** The firmware profile's pilot input → RC channels. */
  rc: (pilot: PilotInput) => RcChannels;
  /** Stop once simulation time reaches this, s. */
  untilS: number;
  /** Called after every step and reply. Return true to stop. */
  onStep?: (truth: TruthState, frame: FirmwareFrame) => boolean | undefined;
}

export interface FreeRunResult {
  truth: TruthState;
  frames: number;
  resets: number;
  stoppedBy: "time" | "callback";
}

/** No frame from the firmware within the link's timeout (architecture section 8, firmware_lost). */
export class FirmwareLostError extends Error {
  constructor(
    readonly waitedMs: number,
    readonly simTimeS: number,
  ) {
    super(
      `no frame from the firmware for ${waitedMs} ms (simulation time ${simTimeS.toFixed(3)} s)`,
    );
    this.name = "FirmwareLostError";
  }
}

/**
 * Runs the lockstep loop: frame → physics step with the frame's actuators → sensors → reply with
 * the pilot's RC. A firmware restart resets the physics to the spawn state. A link timeout throws
 * `FirmwareLostError`; a physics failure throws the physics' `PhysicsInvalidError`, before any bad
 * value reaches the firmware.
 */
export async function runFreeRun(o: FreeRunOptions): Promise<FreeRunResult> {
  let truth = o.physics.reset(o.spawn, o.env);
  let frames = 0;
  let resets = 0;
  for (;;) {
    const x = await o.link.nextFrame();
    if (x.kind === "timeout") throw new FirmwareLostError(x.waitedMs, truth.timeS);
    if (x.kind === "reset") {
      truth = o.physics.reset(o.spawn, o.env);
      resets++;
      continue;
    }
    truth = o.physics.step(x.dtS, x.actuators, o.env);
    o.link.reply(toSensorFrame(truth, o.env), o.rc(o.pilot.latest(truth.timeS)));
    frames++;
    if (o.onStep?.(truth, x) === true) return { truth, frames, resets, stoppedBy: "callback" };
    if (truth.timeS >= o.untilS) return { truth, frames, resets, stoppedBy: "time" };
  }
}
