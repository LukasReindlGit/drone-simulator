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
    const again = fileLogSink(path);
    await expect(again.close()).rejects.toThrow(/EEXIST/);
  });
});

test("sha256Hex", () => {
  // FIPS 180-2 test vector "abc".
  expect(sha256Hex("abc")).toBe("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
});
