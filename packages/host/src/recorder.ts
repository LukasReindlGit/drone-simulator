// The flight recorder (docs/07-architecture.md section 8, "Recorder"): one JSON Lines log per
// session. The first line is the header (aircraft hash, parameter file, spawn, pacing); then one
// line per frame (raw firmware outputs in, actuator commands, RC out, truth state) and one line per
// event (state changes, firmware restarts, gaps, crash, failure). It is what explains a crash, and
// the input for replay tests.
import { createHash } from "node:crypto";
import { once } from "node:events";
import { createWriteStream, mkdirSync, openSync } from "node:fs";
import { dirname } from "node:path";
import { finished } from "node:stream/promises";
import type { RcChannels } from "@drone-sim/firmware-ardupilot";
import type { ActuatorCommands, InitialState, TruthState } from "@drone-sim/physics";

/** Where log lines go. */
export interface LogSink {
  /** Appends one line (no newline in `line`). */
  write(line: string): void;
  /**
   * A promise while the sink's buffer is full, to wait on before writing more; undefined when
   * it can take more now. Without it, a free-run flight on a slow disk buffers its whole log.
   */
  backpressure?(): Promise<void> | undefined;
  /** Flushes and closes. */
  close(): Promise<void>;
}

/** Keeps the lines in memory, for tests. */
export class MemoryLogSink implements LogSink {
  readonly lines: string[] = [];
  closed = false;
  write(line: string): void {
    if (this.closed) throw new Error("log closed");
    this.lines.push(line);
  }
  async close(): Promise<void> {
    this.closed = true;
  }
  /** The lines, parsed. */
  records(): LogRecord[] {
    return this.lines.map((l) => JSON.parse(l) as LogRecord);
  }
}

/**
 * Writes to a new file, creating its directory. Throws at once if the file exists or cannot be
 * created, so that a session fails before the firmware starts, not after the flight.
 */
export function fileLogSink(path: string): LogSink {
  mkdirSync(dirname(path), { recursive: true });
  const fd = openSync(path, "wx");
  const stream = createWriteStream(path, { fd });
  let error: Error | undefined;
  let drain: Promise<void> | undefined;
  stream.on("error", (e) => {
    error = e;
  });
  return {
    write(line) {
      if (error !== undefined) throw error;
      if (!stream.write(`${line}\n`) && drain === undefined) {
        // A stream error rejects `once`; it is kept and thrown by the next write or close.
        drain = once(stream, "drain").then(
          () => {
            drain = undefined;
          },
          (e: Error) => {
            drain = undefined;
            error ??= e;
          },
        );
      }
    },
    backpressure: () => drain,
    async close() {
      if (error !== undefined) throw error;
      stream.end();
      await finished(stream);
    },
  };
}

/** SHA-256 of a text, hex: the aircraft file's identity in the log. */
export function sha256Hex(text: string): string {
  return createHash("sha256").update(text).digest("hex");
}

export interface HeaderRecord {
  type: "header";
  /** Log format version. */
  version: 1;
  /** Wall-clock start, ISO 8601. */
  startedAt: string;
  /** SHA-256 of the compiled SimModel (as JSON), always present. */
  modelHash: string;
  /** SHA-256 of the aircraft file, if the session was started from one. */
  aircraftHash?: string;
  profile: string;
  /** The complete parameter set the firmware was started with. */
  params: Record<string, number>;
  spawn: InitialState;
  pacing: string;
}

export interface FrameRecord {
  type: "frame";
  /** Simulation time after the step, s. */
  t: number;
  frameCount: number;
  /** The firmware's raw outputs (ArduPilot: PWM µs per channel). */
  raw: readonly number[];
  actuators: ActuatorCommands;
  rc: RcChannels;
  truth: TruthState;
}

export interface EventRecord {
  type: "event";
  /** Simulation time of the event, s. */
  t: number;
  event: string;
  [detail: string]: unknown;
}

export type LogRecord = HeaderRecord | FrameRecord | EventRecord;

export class FlightRecorder {
  constructor(private readonly sink: LogSink) {}

  header(h: Omit<HeaderRecord, "type" | "version">): void {
    this.put({ type: "header", version: 1, ...h });
  }

  frame(f: Omit<FrameRecord, "type">): void {
    this.put({ type: "frame", ...f });
  }

  event(t: number, event: string, detail: Record<string, unknown> = {}): void {
    this.put({ type: "event", t, event, ...detail });
  }

  /** See `LogSink.backpressure`. */
  backpressure(): Promise<void> | undefined {
    return this.sink.backpressure?.();
  }

  close(): Promise<void> {
    return this.sink.close();
  }

  private put(r: LogRecord): void {
    this.sink.write(JSON.stringify(r));
  }
}
