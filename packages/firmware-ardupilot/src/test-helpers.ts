// Shared by the tests of this package. Not part of the package API.
import { readFileSync } from "node:fs";
import type { SensorFrame } from "@drone-sim/sensors";
import type { Datagram, DatagramTransport } from "./transport.js";

/** Standard acceleration of gravity g_n in m/s², fixed by the 3rd CGPM (1901). */
export const STANDARD_GRAVITY = 9.80665;

/** At rest, level, at the origin. An accelerometer at rest reads the specific force -g on z (FRD). */
export function restSensors(timeS: number): SensorFrame {
  return {
    timeS,
    gyroFrd: [0, 0, 0],
    accelFrd: [0, 0, -STANDARD_GRAVITY],
    positionNed: [0, 0, 0],
    velocityNed: [0, 0, 0],
    attitudeNedFrd: [1, 0, 0, 0],
  };
}

export interface RecordedPacket {
  note: string;
  frameCount: number;
  bytes: Uint8Array;
}

/** Servo packets recorded from the real SITL image (scripts/record-servo-packets.mjs). */
export function recordedPackets(): RecordedPacket[] {
  const url = new URL("./fixtures/servo-packets.json", import.meta.url);
  const fixture = JSON.parse(readFileSync(url, "utf8")) as {
    packets: { note: string; frameCount: number; hex: string }[];
  };
  return fixture.packets.map((p) => ({
    note: p.note,
    frameCount: p.frameCount,
    bytes: Uint8Array.from(Buffer.from(p.hex, "hex")),
  }));
}

/** The recorded packet with this frame count (the first one, if it was re-sent). */
export function recorded(frameCount: number): Uint8Array {
  const p = recordedPackets().find((x) => x.frameCount === frameCount);
  if (p === undefined) throw new Error(`no recorded packet with frame_count ${frameCount}`);
  return p.bytes;
}

/** An in-memory transport: the test delivers datagrams and reads what the link sent. */
export class MemoryTransport implements DatagramTransport {
  readonly sent: Datagram[] = [];
  closed = false;
  private handler: ((d: Datagram) => void) | undefined;
  private errorHandler: ((e: Error) => void) | undefined;

  onMessage(handler: (d: Datagram) => void): void {
    this.handler = handler;
  }
  onError(handler: (e: Error) => void): void {
    this.errorHandler = handler;
  }
  send(data: Uint8Array, address: string, port: number): void {
    this.sent.push({ data, address, port });
  }
  async close(): Promise<void> {
    this.closed = true;
  }

  /** Delivers a datagram as if SITL sent it from `address:port`. */
  deliver(data: Uint8Array, address = "172.17.0.2", port = 40001): void {
    this.handler?.({ data, address, port });
  }
  fail(e: Error): void {
    this.errorHandler?.(e);
  }
  /** The text of every datagram sent so far. */
  sentText(): string[] {
    return this.sent.map((d) => new TextDecoder().decode(d.data));
  }
}
