import { COPTER_TAILSITTER, FakeFirmware } from "@drone-sim/firmware-ardupilot";
import { RigidBodyPhysics, STANDARD_ENVIRONMENT } from "@drone-sim/physics";
import { NEUTRAL_PILOT, type PilotInput } from "@drone-sim/protocol";
import { describe, expect, test } from "vitest";
import { FirmwareLostError, runFreeRun } from "./free-run.js";
import type { PilotSource } from "./pilot.js";
import { XWING_SPAWN, XWING_TAILSITTER } from "./xwing-tailsitter.js";

/** A pilot that records when it was asked, and arms after 0.01 s. */
class RecordingPilot implements PilotSource {
  readonly asked: number[] = [];
  latest(t: number): PilotInput {
    this.asked.push(t);
    return { ...NEUTRAL_PILOT, buttons: { arm: t > 0.01, mode: 0 } };
  }
}

function setup(firmware: ConstructorParameters<typeof FakeFirmware>[0]) {
  const link = new FakeFirmware(firmware);
  const pilot = new RecordingPilot();
  const options = {
    link,
    physics: new RigidBodyPhysics(XWING_TAILSITTER),
    env: STANDARD_ENVIRONMENT,
    spawn: XWING_SPAWN,
    pilot,
    rc: (p: PilotInput) => COPTER_TAILSITTER.rc(p),
  };
  return { link, pilot, options };
}

describe("runFreeRun", () => {
  test("steps once per frame, replies with the sensors and the pilot's RC, stops on time", async () => {
    const { link, pilot, options } = setup({ frameRateHz: 400, outputs: {} });
    // 0.0499 s at 400 Hz: reached after 20 steps (0.05 s), not after 19 (0.0475 s).
    const r = await runFreeRun({ ...options, untilS: 0.0499 });
    expect(r).toMatchObject({ frames: 20, resets: 0, stoppedBy: "time" });
    expect(r.truth.timeS).toBeCloseTo(0.05, 12);
    expect(link.replies.map((x) => x.frameCount)).toEqual([...Array(20).keys()]);
    // Each reply carries the state after its step and the RC for that time.
    expect(link.replies[0]?.sensors.timeS).toBeCloseTo(1 / 400, 12);
    expect(pilot.asked[0]).toBeCloseTo(1 / 400, 12);
    expect(link.replies[0]?.rc).toEqual([1500, 1500, 1000, 1500, 1000, 1000]);
    expect(link.replies[19]?.rc).toEqual([1500, 1500, 1000, 1500, 1000, 2000]);
    // Standing on its gear (springs nearly settled after 0.05 s): the specific force points up,
    // and up is the nose, body +x, so the accelerometer reads about +g on x.
    expect(link.replies[19]?.sensors.accelFrd[0]).toBeCloseTo(9.80665, 0);
  });

  test("a firmware restart resets the physics to the spawn state", async () => {
    const { link, options } = setup({ frameRateHz: 400, outputs: {}, script: { 10: "reset" } });
    // 0.0299 s: reached after 12 steps of 1/400 s, not within the 10 before the restart.
    const r = await runFreeRun({ ...options, untilS: 0.0299 });
    expect(r.resets).toBe(1);
    // Ten frames, then a restart, then frame 0 again with the time starting over.
    expect(link.replies.map((x) => x.frameCount)).toEqual([
      ...Array(10).keys(),
      ...Array(12).keys(),
    ]);
    expect(link.replies[10]?.sensors.timeS).toBeCloseTo(1 / 400, 12);
  });

  test("the callback can stop the run", async () => {
    const { options } = setup({ outputs: {} });
    let n = 0;
    const r = await runFreeRun({ ...options, untilS: 10, onStep: () => ++n === 5 });
    expect(r).toMatchObject({ frames: 5, stoppedBy: "callback" });
  });

  test("a link timeout is firmware_lost", async () => {
    const { options } = setup({ frameRateHz: 400, outputs: {}, maxFrames: 4 });
    const error = await runFreeRun({ ...options, untilS: 10 }).catch((e: unknown) => e);
    expect(error).toBeInstanceOf(FirmwareLostError);
    expect((error as FirmwareLostError).simTimeS).toBeCloseTo(4 / 400, 12);
  });

  test("motors at full command lift the aircraft off its gear", async () => {
    const full = { motor1: 1, motor2: 1, motor3: 1, motor4: 1 };
    const { options } = setup({ frameRateHz: 400, outputs: full });
    const r = await runFreeRun({ ...options, untilS: 0.5 });
    // Thrust-to-weight 20 N / 6.86 N: well off the ground after 0.5 s.
    expect(r.truth.positionNed[2]).toBeLessThan(-0.5);
  });
});
