import { mkdtempSync, readFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { describe, expect, test } from "vitest";
import { FlightRecorder, fileLogSink, sha256Hex } from "./recorder.js";

describe("fileLogSink", () => {
  test("writes JSON Lines to a new file in a new directory, and never overwrites one", async () => {
    const dir = mkdtempSync(join(tmpdir(), "drone-sim-log-"));
    const path = join(dir, "sessions", "flight.jsonl");
    const r = new FlightRecorder(fileLogSink(path));
    r.event(0.5, "state", { state: "flying" });
    r.event(1, "frames_missed", { missed: 2 });
    await r.close();
    expect(readFileSync(path, "utf8")).toBe(
      '{"type":"event","t":0.5,"event":"state","state":"flying"}\n' +
        '{"type":"event","t":1,"event":"frames_missed","missed":2}\n',
    );
    expect(() => fileLogSink(path)).toThrow(/EEXIST/);
  });

  test("tells the writer to wait while its buffer is full", async () => {
    const dir = mkdtempSync(join(tmpdir(), "drone-sim-log-"));
    const sink = fileLogSink(join(dir, "big.jsonl"));
    expect(sink.backpressure?.()).toBeUndefined();
    // One line larger than the stream's buffer (64 kB by default since Node 22).
    sink.write("x".repeat(200_000));
    const wait = sink.backpressure?.();
    expect(wait).toBeInstanceOf(Promise);
    await wait;
    expect(sink.backpressure?.()).toBeUndefined();
    await sink.close();
  });
});

test("sha256Hex", () => {
  // FIPS 180-2 test vector "abc".
  expect(sha256Hex("abc")).toBe("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
});
