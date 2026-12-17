// FirmwareLink for ArduPilot SITL's JSON backend, in lockstep (docs/07-architecture.md section 4).
import type { SensorFrame } from "@drone-sim/sensors";
import { encodeReply } from "./json-reply.js";
import {
  type FirmwareFrame,
  type FirmwareLink,
  LinkClosedError,
  type LinkEvent,
  type RcChannels,
} from "./link.js";
import { type OutputMap, pwmToActuators, validateOutputMap } from "./outputs.js";
import { decodeServoPacket, FDM_PORT } from "./servo-packet.js";
import { type Datagram, type DatagramTransport, openUdpTransport } from "./transport.js";

/**
 * No servo packet for this long means the firmware is lost (architecture section 8). SITL re-sends
 * an unanswered packet about every 1.1 s (measured, section 14), so 2 s spans at least one re-send.
 */
export const DEFAULT_TIMEOUT_MS = 2000;

export interface ArduPilotLinkOptions {
  /** Which servo output drives which actuator. From the firmware profile. */
  outputMap: OutputMap;
  /** How long `nextFrame()` waits for a new frame before it returns a `timeout` event. */
  timeoutMs?: number;
}

export interface LinkStats {
  /** Frames handed to the session (new frame counts). */
  frames: number;
  /** Duplicates of an answered frame; the previous reply was sent again. */
  duplicatesResent: number;
  /** Duplicates of a frame not answered yet (still being stepped); dropped. */
  duplicatesIgnored: number;
  /** Sum of `missedFrames` over all frames. */
  missedFrames: number;
  /** Firmware restarts seen. */
  resets: number;
  /** Datagrams that were not a well-formed servo packet. */
  invalidPackets: number;
  /** Replies to a frame from before a restart, dropped. */
  staleReplies: number;
  /** Transport errors (e.g. a failed send); SITL re-sends, so one error is not fatal. */
  transportErrors: number;
}

/** What a servo packet means for the lockstep, given the last frame handed out. */
export type Classification =
  | { kind: "new"; missedFrames: number }
  | { kind: "duplicate" }
  | { kind: "reset"; previousFrameCount: number };

/**
 * The lockstep rules (architecture section 4), as a pure function.
 * - Same frame_count from the same sender: SITL re-sent the frame because it got no answer.
 * - frame_count went back, or a packet comes from a different address or port (a new SITL
 *   process; its first packet seen may carry any frame_count): SITL was restarted.
 * - frame_count went up by more than one: a gap; log it and step once anyway.
 * A restart from the same address and port that lands on exactly the last frame_count cannot be
 * told apart from a re-send; it is answered as one, which only repeats one step of state.
 */
export function classifyFrame(
  last: { frameCount: number; sender: string } | undefined,
  frameCount: number,
  sender: string,
): Classification {
  if (last === undefined) return { kind: "new", missedFrames: 0 };
  if (sender !== last.sender || frameCount < last.frameCount) {
    return { kind: "reset", previousFrameCount: last.frameCount };
  }
  if (frameCount === last.frameCount) return { kind: "duplicate" };
  return { kind: "new", missedFrames: frameCount - last.frameCount - 1 };
}

interface Pending {
  frame: FirmwareFrame;
  address: string;
  port: number;
}

export class ArduPilotJsonLink implements FirmwareLink {
  /** Opens a link on a UDP socket bound to `address:port` (default port 9002). */
  static async open(
    options: ArduPilotLinkOptions & { address: string; port?: number },
  ): Promise<ArduPilotJsonLink> {
    const transport = await openUdpTransport(options.port ?? FDM_PORT, options.address);
    return new ArduPilotJsonLink(transport, options);
  }

  private readonly outputMap: OutputMap;
  private readonly timeoutMs: number;
  private readonly queue: (Pending | LinkEvent)[] = [];
  private waiter: ((item: Pending | LinkEvent) => void) | undefined;
  private rejectWaiter: ((e: Error) => void) | undefined;
  /** The newest frame accepted from the firmware. */
  private last: { frameCount: number; sender: string } | undefined;
  /** The frame returned by nextFrame() and not answered yet. */
  private awaiting: Pending | undefined;
  /** Set when a restart made `awaiting` obsolete; its reply is dropped. */
  private staleAwaiting = false;
  /** The last reply sent, for re-sending on a duplicate. */
  private lastReply: { frameCount: number; bytes: Uint8Array } | undefined;
  private closed = false;
  private readonly counters: LinkStats = {
    frames: 0,
    duplicatesResent: 0,
    duplicatesIgnored: 0,
    missedFrames: 0,
    resets: 0,
    invalidPackets: 0,
    staleReplies: 0,
    transportErrors: 0,
  };
  lastTransportError: Error | undefined;

  constructor(
    private readonly transport: DatagramTransport,
    options: ArduPilotLinkOptions,
  ) {
    validateOutputMap(options.outputMap);
    this.outputMap = options.outputMap;
    this.timeoutMs = options.timeoutMs ?? DEFAULT_TIMEOUT_MS;
    transport.onMessage((d) => this.onDatagram(d));
    transport.onError((e) => {
      this.counters.transportErrors++;
      this.lastTransportError = e;
    });
  }

  stats(): Readonly<LinkStats> {
    return { ...this.counters };
  }

  nextFrame(): Promise<FirmwareFrame | LinkEvent> {
    if (this.closed) return Promise.reject(new LinkClosedError());
    if (this.waiter !== undefined) {
      return Promise.reject(new Error("nextFrame() called again before the last call resolved"));
    }
    if (this.awaiting !== undefined && !this.staleAwaiting) {
      return Promise.reject(
        new Error(
          `reply to frame ${this.awaiting.frame.frameCount} before asking for the next one`,
        ),
      );
    }
    const item = this.queue.shift();
    if (item !== undefined) return Promise.resolve(this.handOut(item));
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        this.waiter = undefined;
        this.rejectWaiter = undefined;
        resolve({ kind: "timeout", waitedMs: this.timeoutMs });
      }, this.timeoutMs);
      this.waiter = (x) => {
        clearTimeout(timer);
        this.waiter = undefined;
        this.rejectWaiter = undefined;
        resolve(this.handOut(x));
      };
      this.rejectWaiter = (e) => {
        clearTimeout(timer);
        this.waiter = undefined;
        this.rejectWaiter = undefined;
        reject(e);
      };
    });
  }

  reply(sensors: SensorFrame, rc: RcChannels): void {
    if (this.closed) throw new LinkClosedError();
    const a = this.awaiting;
    if (a === undefined) throw new Error("reply() without a frame to answer");
    if (this.staleAwaiting) {
      // The firmware restarted while this frame was being stepped; the old instance is gone.
      this.awaiting = undefined;
      this.staleAwaiting = false;
      this.counters.staleReplies++;
      return;
    }
    const bytes = new TextEncoder().encode(encodeReply(sensors, rc));
    this.transport.send(bytes, a.address, a.port);
    this.lastReply = { frameCount: a.frame.frameCount, bytes };
    this.awaiting = undefined;
  }

  async close(): Promise<void> {
    if (this.closed) return;
    this.closed = true;
    this.rejectWaiter?.(new LinkClosedError());
    await this.transport.close();
  }

  private handOut(item: Pending | LinkEvent): FirmwareFrame | LinkEvent {
    if ("kind" in item) return item;
    this.awaiting = item;
    this.staleAwaiting = false;
    return item.frame;
  }

  private push(item: Pending | LinkEvent): void {
    const w = this.waiter;
    if (w !== undefined) w(item);
    else this.queue.push(item);
  }

  private onDatagram(d: Datagram): void {
    if (this.closed) return;
    const packet = decodeServoPacket(d.data);
    if (packet === undefined) {
      this.counters.invalidPackets++;
      return;
    }
    const sender = `${d.address}:${d.port}`;
    const c = classifyFrame(this.last, packet.frameCount, sender);
    if (c.kind === "duplicate") {
      if (this.lastReply !== undefined && this.lastReply.frameCount === packet.frameCount) {
        this.transport.send(this.lastReply.bytes, d.address, d.port);
        this.counters.duplicatesResent++;
      } else {
        this.counters.duplicatesIgnored++;
      }
      return;
    }
    let missedFrames = 0;
    if (c.kind === "reset") {
      this.counters.resets++;
      this.lastReply = undefined;
      // Frames of the old instance that the session has not taken yet are obsolete.
      for (let i = this.queue.length - 1; i >= 0; i--) {
        const q = this.queue[i] as Pending | LinkEvent;
        if (!("kind" in q)) this.queue.splice(i, 1);
      }
      if (this.awaiting !== undefined) this.staleAwaiting = true;
      this.push({
        kind: "reset",
        previousFrameCount: c.previousFrameCount,
        frameCount: packet.frameCount,
      });
    } else {
      missedFrames = c.missedFrames;
      this.counters.missedFrames += missedFrames;
    }
    this.last = { frameCount: packet.frameCount, sender };
    this.counters.frames++;
    this.push({
      frame: {
        kind: "frame",
        frameCount: packet.frameCount,
        frameRateHz: packet.frameRateHz,
        dtS: 1 / packet.frameRateHz,
        missedFrames,
        actuators: pwmToActuators(packet.pwm, this.outputMap),
        raw: packet.pwm,
      },
      address: d.address,
      port: d.port,
    });
  }
}
