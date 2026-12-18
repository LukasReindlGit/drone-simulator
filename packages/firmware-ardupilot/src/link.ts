// The FirmwareLink contract (docs/07-architecture.md sections 3 and 4). It is firmware-agnostic:
// the session sees frames with actuator commands and replies with a SensorFrame. Packets, JSON and
// channel numbers stay inside each implementation.
import type { ActuatorCommands } from "@drone-sim/physics";
import type { SensorFrame } from "@drone-sim/sensors";

/** One step requested by the firmware. Answer it with exactly one `reply()`. */
export interface FirmwareFrame {
  kind: "frame";
  /** The firmware's frame counter. Goes up by one per accepted reply. */
  frameCount: number;
  /** Rate the firmware runs the physics at, in Hz. */
  frameRateHz: number;
  /** Integration step for this frame in s: 1 / frameRateHz, never derived from a gap. */
  dtS: number;
  /**
   * Frames skipped since the previous one (frame_count jumped by more than one). 0 normally. The
   * session logs it and steps once with `dtS` anyway.
   */
  missedFrames: number;
  /** Actuator outputs for this step, mapped through the firmware profile's output map. */
  actuators: ActuatorCommands;
  /**
   * The firmware's raw outputs (for ArduPilot: PWM in µs per channel, 0 = no output). For the flight
   * recorder only; control code reads `actuators`.
   */
  raw: readonly number[];
}

/**
 * Something other than a step happened.
 * - `reset`: the firmware restarted (its frame counter went back). Reset the physics to the spawn
 *   state; the frame that showed the restart comes from the next `nextFrame()`.
 * - `timeout`: no new frame within the timeout. The firmware is gone or hangs.
 */
export type LinkEvent =
  | { kind: "reset"; previousFrameCount: number; frameCount: number }
  | { kind: "timeout"; waitedMs: number };

/**
 * RC input for the firmware, in its own units (for ArduPilot: PWM in µs, index 0 = channel 1).
 * Produced by the firmware profile from the pilot input; the session only passes it through.
 */
export type RcChannels = readonly number[];

export interface FirmwareLink {
  /** The next frame to step, or an event. Resolves with a `timeout` event, never hangs. */
  nextFrame(): Promise<FirmwareFrame | LinkEvent>;
  /**
   * Answers the frame last returned by `nextFrame()` with the state after stepping it. Throws
   * `NonFiniteValueError` instead of sending a non-finite value.
   */
  reply(sensors: SensorFrame, rc: RcChannels): void;
  /** Releases the link's resources. Pending and later `nextFrame()` calls reject. */
  close(): Promise<void>;
}

/** How a firmware process ended. */
export interface FirmwareExit {
  /** Exit code, if the process exited on its own. */
  code: number | null;
  /** Signal that ended the process, if one did. */
  signal: string | null;
  /** What was observed, for the log and the UI. */
  detail: string;
}

/**
 * One running firmware: its link, and the process behind it (docs/07-architecture.md section 8:
 * the session watches both). The session's launcher starts it from a parameter set.
 */
export interface FirmwareInstance {
  link: FirmwareLink;
  /** Resolves once the firmware process has ended, for whatever reason. Never rejects. */
  exited: Promise<FirmwareExit>;
  /** Stops the firmware and closes the link. Safe to call more than once. */
  stop(): Promise<void>;
}

/** Thrown when a reply would carry NaN or ±Infinity. Nothing is sent. */
export class NonFiniteValueError extends Error {
  constructor(
    readonly path: string,
    readonly value: number,
  ) {
    super(`refusing to send non-finite value ${value} at ${path}`);
    this.name = "NonFiniteValueError";
  }
}

/** Thrown by `nextFrame()` after `close()`. */
export class LinkClosedError extends Error {
  constructor() {
    super("firmware link closed");
    this.name = "LinkClosedError";
  }
}
