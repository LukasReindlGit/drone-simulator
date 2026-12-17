// A FirmwareLink with no firmware behind it, for tests (docs/07-architecture.md section 9). It drives
// the physics with scripted actuator outputs and checks the lockstep contract like the real link.
import type { ActuatorCommands } from "@drone-sim/physics";
import type { SensorFrame } from "@drone-sim/sensors";
import { encodeReply } from "./json-reply.js";
import {
  type FirmwareFrame,
  type FirmwareLink,
  LinkClosedError,
  type LinkEvent,
  type RcChannels,
} from "./link.js";

export interface FakeFirmwareOptions {
  /** Frame rate in Hz; the step is 1 / frameRateHz. Default 1200, SITL's default. */
  frameRateHz?: number;
  /** Outputs for every frame, or a function of the frame count and the last reply. */
  outputs:
    | ActuatorCommands
    | ((frameCount: number, last: SensorFrame | undefined) => ActuatorCommands);
  /**
   * Scripted events, keyed by the number of frames handed out before the event (0 = before the
   * first frame). `reset` restarts the frame counter at 0, `timeout` returns one timeout event,
   * `gap` skips the given number of frame counts.
   */
  script?: Readonly<Record<number, "reset" | "timeout" | { gap: number }>>;
  /** After this many frames, every `nextFrame()` returns a timeout (the firmware is gone). */
  maxFrames?: number;
}

export interface FakeReply {
  frameCount: number;
  sensors: SensorFrame;
  rc: RcChannels;
}

export class FakeFirmware implements FirmwareLink {
  private readonly frameRateHz: number;
  private nextCount = 0;
  private handedOut = 0;
  private awaiting: FirmwareFrame | undefined;
  private readonly firedScript = new Set<number>();
  private closed = false;
  /** Every reply, in order. */
  readonly replies: FakeReply[] = [];

  constructor(private readonly options: FakeFirmwareOptions) {
    this.frameRateHz = options.frameRateHz ?? 1200;
    if (!(this.frameRateHz > 0)) throw new RangeError("frameRateHz must be positive");
  }

  nextFrame(): Promise<FirmwareFrame | LinkEvent> {
    if (this.closed) return Promise.reject(new LinkClosedError());
    if (this.awaiting !== undefined) {
      return Promise.reject(
        new Error(`reply to frame ${this.awaiting.frameCount} before asking for the next one`),
      );
    }
    if (this.options.maxFrames !== undefined && this.handedOut >= this.options.maxFrames) {
      return Promise.resolve({ kind: "timeout", waitedMs: 0 });
    }
    let missedFrames = 0;
    const step = this.options.script?.[this.handedOut];
    if (step !== undefined && !this.firedScript.has(this.handedOut)) {
      this.firedScript.add(this.handedOut);
      if (step === "timeout") return Promise.resolve({ kind: "timeout", waitedMs: 0 });
      if (step === "reset") {
        const previousFrameCount = this.nextCount - 1;
        this.nextCount = 0;
        return Promise.resolve({ kind: "reset", previousFrameCount, frameCount: 0 });
      }
      missedFrames = step.gap;
      this.nextCount += step.gap;
    }
    const frameCount = this.nextCount++;
    const o = this.options.outputs;
    const actuators = typeof o === "function" ? o(frameCount, this.replies.at(-1)?.sensors) : o;
    const frame: FirmwareFrame = {
      kind: "frame",
      frameCount,
      frameRateHz: this.frameRateHz,
      dtS: 1 / this.frameRateHz,
      missedFrames,
      actuators: { ...actuators },
      raw: [],
    };
    this.handedOut++;
    this.awaiting = frame;
    return Promise.resolve(frame);
  }

  reply(sensors: SensorFrame, rc: RcChannels): void {
    if (this.closed) throw new LinkClosedError();
    const a = this.awaiting;
    if (a === undefined) throw new Error("reply() without a frame to answer");
    // Same checks as the real link: throws NonFiniteValueError before anything is recorded.
    encodeReply(sensors, rc);
    this.replies.push({ frameCount: a.frameCount, sensors, rc });
    this.awaiting = undefined;
  }

  async close(): Promise<void> {
    this.closed = true;
  }
}
