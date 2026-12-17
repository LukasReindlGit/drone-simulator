import { describe, expect, test } from "vitest";
import { FakeFirmware } from "./fake-firmware.js";
import {
  type FirmwareFrame,
  type FirmwareLink,
  LinkClosedError,
  type LinkEvent,
  NonFiniteValueError,
} from "./link.js";
import { restSensors } from "./test-helpers.js";

function asFrame(x: FirmwareFrame | LinkEvent): FirmwareFrame {
  if (x.kind !== "frame") throw new Error(`expected a frame, got ${JSON.stringify(x)}`);
  return x;
}

describe("FakeFirmware", () => {
  test("hands out frames with fixed outputs in lockstep and records the replies", async () => {
    const link: FirmwareLink = new FakeFirmware({ frameRateHz: 400, outputs: { motor1: 0.5 } });
    for (let i = 0; i < 3; i++) {
      const f = asFrame(await link.nextFrame());
      expect(f).toEqual({
        kind: "frame",
        frameCount: i,
        frameRateHz: 400,
        dtS: 1 / 400,
        missedFrames: 0,
        actuators: { motor1: 0.5 },
        raw: [],
      });
      link.reply(restSensors((i + 1) / 400), [1500]);
    }
    expect((link as FakeFirmware).replies.map((r) => r.frameCount)).toEqual([0, 1, 2]);
    expect((link as FakeFirmware).replies[2]?.sensors.timeS).toBe(3 / 400);
  });

  test("defaults to SITL's 1200 Hz", async () => {
    const f = asFrame(await new FakeFirmware({ outputs: {} }).nextFrame());
    expect(f.dtS).toBe(1 / 1200);
  });

  test("outputs can depend on the frame count and the last reply", async () => {
    const fake = new FakeFirmware({
      outputs: (n, last) => ({ motor1: n === 0 ? 0 : (last?.timeS ?? -1) }),
    });
    expect(asFrame(await fake.nextFrame()).actuators).toEqual({ motor1: 0 });
    fake.reply(restSensors(0.25), []);
    expect(asFrame(await fake.nextFrame()).actuators).toEqual({ motor1: 0.25 });
  });

  test("scripted reset, gap and timeout", async () => {
    const fake = new FakeFirmware({
      outputs: {},
      script: { 2: "reset", 3: { gap: 5 }, 4: "timeout" },
    });
    const seen: (string | number)[] = [];
    for (let i = 0; i < 7; i++) {
      const x = await fake.nextFrame();
      if (x.kind === "frame") {
        seen.push(x.missedFrames > 0 ? `${x.frameCount} (missed ${x.missedFrames})` : x.frameCount);
        fake.reply(restSensors(0), []);
      } else {
        seen.push(x.kind === "reset" ? `reset ${x.previousFrameCount}→${x.frameCount}` : x.kind);
      }
    }
    expect(seen).toEqual([0, 1, "reset 1→0", 0, "6 (missed 5)", "timeout", 7]);
  });

  test("after maxFrames the firmware is gone: every call times out", async () => {
    const fake = new FakeFirmware({ outputs: {}, maxFrames: 1 });
    await fake.nextFrame();
    fake.reply(restSensors(0), []);
    expect((await fake.nextFrame()).kind).toBe("timeout");
    expect((await fake.nextFrame()).kind).toBe("timeout");
  });

  test("enforces the same contract as the real link", async () => {
    const fake = new FakeFirmware({ outputs: {} });
    expect(() => fake.reply(restSensors(0), [])).toThrow(/without a frame/);
    await fake.nextFrame();
    await expect(fake.nextFrame()).rejects.toThrow(/reply to frame 0/);
    expect(() => fake.reply({ ...restSensors(0), timeS: Number.NaN }, [])).toThrow(
      NonFiniteValueError,
    );
    expect(fake.replies).toHaveLength(0);
    fake.reply(restSensors(0), []);
    await fake.close();
    await expect(fake.nextFrame()).rejects.toBeInstanceOf(LinkClosedError);
  });
});
