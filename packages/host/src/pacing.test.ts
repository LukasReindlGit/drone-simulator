import { describe, expect, test } from "vitest";
import { MAX_LAG_MS, Pacer } from "./pacing.js";
import { FakeClock } from "./test-helpers.js";

describe("Pacer", () => {
  test("real-time: sleeps until the wall clock reaches the simulation time", async () => {
    const clock = new FakeClock();
    const p = new Pacer("real-time", clock);
    p.anchor(0);
    // 1200 Hz frames that take no wall time: each one waits out its own 0.833 ms, but waits under
    // 1 ms are skipped and made good on the next frame, so after 2 s of simulation 2 s of wall
    // time have passed.
    for (let i = 1; i <= 2400; i++) await p.pace(i / 1200);
    expect(clock.t).toBeCloseTo(2000, 6);
    expect(clock.sleeps.every((ms) => ms >= 1)).toBe(true);
    expect(clock.sleeps.length).toBe(1200);
    expect(p.realTimeFactor).toBeCloseTo(1, 6);
  });

  test("free-run, then real-time: no catching up with the raced-through time", async () => {
    const clock = new FakeClock();
    const p = new Pacer("free-run", clock);
    p.anchor(0);
    // 10 s of simulation in 1 s of wall time: free-run does not wait.
    for (let i = 1; i <= 100; i++) {
      clock.t += 10;
      await p.pace(i * 0.1);
    }
    expect(clock.sleeps).toEqual([]);
    p.setMode("real-time", 10);
    expect(p.mode).toBe("real-time");
    // From here on, 0.5 s of simulation takes 0.5 s of wall time (hand calculation: the anchor is
    // (1000 ms, 10 s); the frame at 10.5 s is due at 1500 ms).
    await p.pace(10.5);
    expect(clock.t).toBeCloseTo(1500, 9);
    // Switching to the same mode again is no re-anchor.
    p.setMode("real-time", 0);
    await p.pace(11);
    expect(clock.t).toBeCloseTo(2000, 9);
  });

  test("real-time: steps slower than real time are not waited for, and the factor shows it", async () => {
    const clock = new FakeClock();
    const p = new Pacer("real-time", clock);
    p.anchor(10);
    // Each 2.5 ms step takes 5 ms of wall time: half real time.
    for (let i = 1; i <= 400; i++) {
      clock.t += 5;
      await p.pace(10 + i * 0.0025);
    }
    expect(clock.sleeps).toEqual([]);
    expect(p.realTimeFactor).toBeCloseTo(0.5, 6);
  });

  test("real-time: after a stall the loop does not run faster than real time to catch up", async () => {
    const clock = new FakeClock();
    const p = new Pacer("real-time", clock);
    p.anchor(0);
    await p.pace(0.01);
    expect(clock.t).toBeCloseTo(10, 9);
    clock.t += MAX_LAG_MS + 400; // a 500 ms stall during the next step
    await p.pace(0.02);
    expect(clock.sleeps).toEqual([10]);
    // From here simulation and wall time advance together again: 10 ms per 10 ms step.
    const before = clock.t;
    await p.pace(0.03);
    expect(clock.t - before).toBeCloseTo(10, 9);
  });

  test("real-time: a reset re-anchors the timeline", async () => {
    const clock = new FakeClock();
    const p = new Pacer("real-time", clock);
    p.anchor(5);
    await p.pace(5.5);
    expect(clock.t).toBeCloseTo(500, 9);
    // The physics restarts at time 0: no wait for the 5 s already flown, no jump.
    p.anchor(0);
    await p.pace(0.1);
    expect(clock.t).toBeCloseTo(600, 9);
  });

  test("free-run: never sleeps, and reports how much faster than real time it ran", async () => {
    const clock = new FakeClock();
    const p = new Pacer("free-run", clock);
    p.anchor(0);
    // 1.25 ms steps that take 0.125 ms of wall time each: 10 s of simulation in 1 s.
    for (let i = 1; i <= 8000; i++) {
      clock.t += 0.125;
      await p.pace(i / 800);
    }
    expect(clock.sleeps).toEqual([]);
    expect(clock.t).toBe(1000);
    expect(p.realTimeFactor).toBeCloseTo(10, 6);
  });
});
