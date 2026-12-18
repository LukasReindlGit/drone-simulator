import {
  COPTER_TAILSITTER,
  type FirmwareProfile,
  formatParamFile,
} from "@drone-sim/firmware-ardupilot";
import {
  type ActuatorCommands,
  type Environment,
  type InitialState,
  type Physics,
  PhysicsInvalidError,
  RigidBodyPhysics,
  STANDARD_GRAVITY_MPS2,
  type TruthState,
} from "@drone-sim/physics";
import { describe, expect, test } from "vitest";
import { type EventRecord, type FrameRecord, MemoryLogSink } from "./recorder.js";
import {
  checkSanity,
  DEFAULT_SANITY_LIMITS,
  type Flight,
  Session,
  type SessionOptions,
  type SessionState,
} from "./session.js";
import {
  ConstantPilot,
  FakeClock,
  FakeLauncher,
  type FakeLauncherOptions,
} from "./test-helpers.js";
import { XWING_REST_HEIGHT_M, XWING_SPAWN, XWING_TAILSITTER } from "./xwing-tailsitter.js";

const FLIGHT: Flight = {
  model: XWING_TAILSITTER,
  spawn: XWING_SPAWN,
  pilot: new ConstantPilot(),
  aircraftHash: "abc123",
};

function setup(
  firmware: FakeLauncherOptions,
  options: Partial<SessionOptions> = {},
): {
  session: Session;
  launcher: FakeLauncher;
  log: MemoryLogSink;
  clock: FakeClock;
  states: SessionState["kind"][];
} {
  const launcher = new FakeLauncher(firmware);
  const log = new MemoryLogSink();
  const clock = new FakeClock();
  const states: SessionState["kind"][] = [];
  const session = new Session({
    profile: COPTER_TAILSITTER,
    launcher,
    pacing: "free-run",
    openLog: () => log,
    clock,
    onState: (s) => states.push(s.kind),
    ...options,
  });
  return { session, launcher, log, clock, states };
}

/** Stops the session once `n` frames have been answered. */
function stopAfter(n: number, get: () => Session): Partial<SessionOptions> {
  return {
    onFrame: () => {
      if (get().frames === n) get().stop();
    },
  };
}

const events = (log: MemoryLogSink) =>
  log.records().filter((r): r is EventRecord => r.type === "event");
const frames = (log: MemoryLogSink) =>
  log.records().filter((r): r is FrameRecord => r.type === "frame");

/** A physics that behaves like the real one until `afterSteps`, then does `bad` instead. */
function breakingPhysics(afterSteps: number, bad: (good: TruthState) => TruthState): Physics {
  const real = new RigidBodyPhysics(XWING_TAILSITTER);
  let steps = 0;
  return {
    reset: (initial: InitialState, env: Environment) => real.reset(initial, env),
    step(dtS: number, cmd: ActuatorCommands, env: Environment) {
      const t = real.step(dtS, cmd, env);
      return ++steps > afterSteps ? bad(t) : t;
    },
  };
}

describe("Session: the states of section 8", () => {
  test("idle → starting → waiting_for_firmware → flying → idle on stop", async () => {
    let session: Session | undefined;
    const s = setup(
      { frameRateHz: 400, outputs: {} },
      stopAfter(40, () => session as Session),
    );
    session = s.session;
    expect(session.state.kind).toBe("idle");
    const end = await session.fly(FLIGHT);
    expect(end).toEqual({ kind: "idle" });
    expect(s.states).toEqual(["starting", "waiting_for_firmware", "flying", "idle"]);
    expect(session.frames).toBe(40);
    expect(session.truth?.timeS).toBeCloseTo(40 / 400, 12);
    // The firmware was started with the profile's complete parameter set and output map, and
    // stopped again once.
    expect(s.launcher.launches).toHaveLength(1);
    expect(formatParamFile(s.launcher.launches[0]?.params ?? new Map())).toBe(
      formatParamFile(COPTER_TAILSITTER.params(XWING_TAILSITTER)),
    );
    expect(s.launcher.launches[0]?.outputs).toEqual(COPTER_TAILSITTER.outputs(XWING_TAILSITTER));
    expect(s.launcher.stops).toBe(1);
    // Every frame was answered, with the profile's RC for the pilot input.
    expect(s.launcher.firmware?.replies).toHaveLength(40);
    expect(s.launcher.firmware?.replies[0]?.rc).toEqual(
      COPTER_TAILSITTER.rc(FLIGHT.pilot.latest(0)),
    );
    expect(s.log.closed).toBe(true);
  });

  test("a second flight after the first one ended, with its own log", async () => {
    let session: Session | undefined;
    const logs: MemoryLogSink[] = [];
    const s = setup(
      { frameRateHz: 400, outputs: {} },
      {
        ...stopAfter(5, () => session as Session),
        openLog: () => {
          logs.push(new MemoryLogSink());
          return logs.at(-1) as MemoryLogSink;
        },
      },
    );
    session = s.session;
    await session.fly(FLIGHT);
    expect(await session.fly(FLIGHT)).toEqual({ kind: "idle" });
    expect(s.launcher.launches).toHaveLength(2);
    expect(s.launcher.stops).toBe(2);
    expect(session.frames).toBe(5);
    expect(logs).toHaveLength(2);
    for (const log of logs) {
      expect(log.closed).toBe(true);
      expect(frames(log)).toHaveLength(5);
    }
  });

  test("fly() needs idle; acknowledge() needs crashed or failed", async () => {
    const s = setup({ outputs: {}, failLaunch: "no docker" });
    expect(() => s.session.acknowledge()).toThrow(/crashed or failed/);
    await s.session.fly(FLIGHT);
    await expect(s.session.fly(FLIGHT)).rejects.toThrow(/idle/);
    s.session.acknowledge();
    expect(s.session.state).toEqual({ kind: "idle" });
  });

  test("a firmware restart resets the physics and keeps flying", async () => {
    let session: Session | undefined;
    const s = setup(
      { frameRateHz: 400, outputs: {}, script: { 10: "reset" } },
      stopAfter(15, () => session as Session),
    );
    session = s.session;
    expect(await session.fly(FLIGHT)).toEqual({ kind: "idle" });
    expect(session.resets).toBe(1);
    expect(s.states).toEqual(["starting", "waiting_for_firmware", "flying", "idle"]);
    // Ten frames, then the time starts over: frame 15 is the 5th after the restart.
    expect(session.truth?.timeS).toBeCloseTo(5 / 400, 12);
    expect(events(s.log).find((e) => e.event === "firmware_reset")).toMatchObject({
      previousFrameCount: 9,
      frameCount: 0,
    });
  });

  test("a gap in the frame counter is logged and stepped over with the frame rate's dt", async () => {
    let session: Session | undefined;
    const s = setup(
      { frameRateHz: 400, outputs: {}, script: { 5: { gap: 3 } } },
      stopAfter(10, () => session as Session),
    );
    session = s.session;
    await session.fly(FLIGHT);
    expect(events(s.log).find((e) => e.event === "frames_missed")).toMatchObject({
      missed: 3,
      frameCount: 8,
    });
    expect(session.truth?.timeS).toBeCloseTo(10 / 400, 12);
  });

  test("the end state is entered only once the firmware is stopped and the log closed", async () => {
    let session: Session | undefined;
    const seen: { stopsDone: number; logClosed: boolean }[] = [];
    let during: Promise<string> | undefined;
    const s = setup(
      { frameRateHz: 400, outputs: {}, stopDelayMs: 50 },
      {
        onFrame: () => {
          const me = session as Session;
          if (me.frames !== 5) return;
          me.stop();
          // 20 ms later the firmware is still stopping.
          setTimeout(() => {
            during = me.fly(FLIGHT).then(
              () => "flew",
              (e: Error) => e.message,
            );
          }, 20);
        },
        onState: (st) => {
          if (st.kind === "idle") {
            seen.push({ stopsDone: s.launcher.stopsDone, logClosed: s.log.closed });
          }
        },
      },
    );
    session = s.session;
    await session.fly(FLIGHT);
    expect(seen).toEqual([{ stopsDone: 1, logClosed: true }]);
    // During the teardown the session still reported its running state, so fly() was refused.
    expect(await during).toBe("fly() needs the idle state, not flying");
    expect(session.state).toEqual({ kind: "idle" });
    // The end state was logged before the log closed.
    expect(events(s.log).at(-1)).toMatchObject({ event: "state", state: "idle" });
  });

  test("stop while the firmware is starting goes straight back to idle", async () => {
    const s = setup({ outputs: {}, launchDelayMs: 50 });
    setTimeout(() => s.session.stop(), 10);
    expect(await s.session.fly(FLIGHT)).toEqual({ kind: "idle" });
    expect(s.states).toEqual(["starting", "idle"]);
    expect(s.launcher.stops).toBe(1);
  });

  test("stop while the firmware is starting, and the start fails: idle, not a failure", async () => {
    const s = setup({ outputs: {}, launchDelayMs: 50, failLaunch: "no docker" });
    setTimeout(() => s.session.stop(), 10);
    expect(await s.session.fly(FLIGHT)).toEqual({ kind: "idle" });
  });

  test("stop while waiting for the first frame", async () => {
    const s = setup({ outputs: {}, hang: true });
    setTimeout(() => s.session.stop(), 10);
    expect(await s.session.fly(FLIGHT)).toEqual({ kind: "idle" });
    expect(s.states).toEqual(["starting", "waiting_for_firmware", "idle"]);
    expect(s.launcher.stops).toBe(1);
  });
});

describe("Session: failures end in named states", () => {
  test("start_failed: the firmware did not start", async () => {
    const s = setup({ outputs: {}, failLaunch: "docker: command not found" });
    const end = await s.session.fly(FLIGHT);
    expect(end).toEqual({
      kind: "failed",
      failure: { kind: "start_failed", message: "docker: command not found" },
    });
    expect(s.states).toEqual(["starting", "failed"]);
    expect(s.log.records()[0]?.type).toBe("header");
  });

  test("start_failed: the flight log cannot be opened; the firmware is not started", async () => {
    const s = setup(
      { outputs: {} },
      {
        openLog: () => {
          throw new Error("EEXIST: file already exists");
        },
      },
    );
    expect(await s.session.fly(FLIGHT)).toEqual({
      kind: "failed",
      failure: {
        kind: "start_failed",
        message: "the flight log could not be opened: EEXIST: file already exists",
      },
    });
    expect(s.launcher.launches).toHaveLength(0);
    expect(s.states).toEqual(["failed"]);
  });

  test("start_failed: the profile cannot make a parameter file for the aircraft", async () => {
    const refusing: FirmwareProfile = {
      name: "refusing",
      params: () => {
        throw new RangeError("not a quad X tailsitter");
      },
      outputs: (m) => COPTER_TAILSITTER.outputs(m),
      rc: (p) => COPTER_TAILSITTER.rc(p),
    };
    const s = setup({ outputs: {} }, { profile: refusing });
    const end = await s.session.fly(FLIGHT);
    expect(end).toMatchObject({
      failure: { kind: "start_failed", message: "not a quad X tailsitter" },
    });
    expect(s.launcher.launches).toHaveLength(0);
    expect(s.log.records()[0]).toMatchObject({ type: "header", params: {} });
  });

  test("no_first_frame: the firmware started but never sent a frame", async () => {
    const s = setup(
      { outputs: {}, maxFrames: 0, timeoutWaitMs: 2000 },
      { firstFrameTimeoutMs: 5000 },
    );
    const end = await s.session.fly(FLIGHT);
    // Three link timeouts of 2 s: 6 s ≥ 5 s.
    expect(end).toEqual({
      kind: "failed",
      failure: {
        kind: "no_first_frame",
        message: "no frame from the firmware within 6000 ms of starting it",
      },
    });
    expect(s.states).toEqual(["starting", "waiting_for_firmware", "failed"]);
    expect(s.launcher.stops).toBe(1);
  });

  test("link_timeout: frames stop coming while flying; physics frozen at the last frame", async () => {
    const s = setup({ frameRateHz: 400, outputs: {}, maxFrames: 20 });
    const end = await s.session.fly(FLIGHT);
    expect(end.kind).toBe("failed");
    if (end.kind !== "failed") return;
    expect(end.failure.kind).toBe("link_timeout");
    expect(end.failure.message).toBe("no frame from the firmware for 2000 ms");
    expect(end.failure.lastGood?.timeS).toBeCloseTo(20 / 400, 12);
    expect(s.states).toEqual(["starting", "waiting_for_firmware", "flying", "failed"]);
    expect(s.launcher.stops).toBe(1);
    expect(s.log.closed).toBe(true);
  });

  test("sitl_exited: the firmware process ends mid-flight", async () => {
    const s = setup({ frameRateHz: 400, outputs: {}, exitAfterCalls: 30 });
    const end = await s.session.fly(FLIGHT);
    expect(end.kind).toBe("failed");
    if (end.kind !== "failed") return;
    expect(end.failure).toMatchObject({
      kind: "sitl_exited",
      message: "the firmware exited: killed (fake)",
      exit: { code: 137, signal: null, detail: "killed (fake)" },
    });
    expect(end.failure.lastGood?.timeS).toBeCloseTo(30 / 400, 12);
    expect(s.session.frames).toBe(30);
    // The last log line is the failure, after the 30th frame.
    const records = s.log.records();
    expect(frames(s.log)).toHaveLength(30);
    expect(records.at(-1)).toMatchObject({ type: "event", event: "state", state: "failed" });
  });

  test("sitl_exited before the first frame carries no state", async () => {
    const s = setup({ outputs: {}, exitAfterCalls: 0 });
    const end = await s.session.fly(FLIGHT);
    expect(end).toEqual({
      kind: "failed",
      failure: {
        kind: "sitl_exited",
        message: "the firmware exited: killed (fake)",
        exit: { code: 137, signal: null, detail: "killed (fake)" },
      },
    });
    expect(s.states).toEqual(["starting", "waiting_for_firmware", "failed"]);
  });

  test("physics_invalid: a force source went non-finite; nothing bad is sent", async () => {
    const physics = breakingPhysics(25, () => {
      throw new PhysicsInvalidError("rotor 2 produced a non-finite value", "rotor 2");
    });
    const s = setup({ frameRateHz: 400, outputs: {} }, { physics: () => physics });
    const end = await s.session.fly(FLIGHT);
    expect(end).toMatchObject({
      kind: "failed",
      failure: {
        kind: "physics_invalid",
        source: "rotor 2",
        message: "rotor 2 produced a non-finite value",
      },
    });
    if (end.kind !== "failed") return;
    expect(end.failure.lastGood?.timeS).toBeCloseTo(25 / 400, 12);
    // The frame that failed was not answered.
    expect(s.launcher.firmware?.replies).toHaveLength(25);
  });

  test("physics_invalid: the state left the sanity limits", async () => {
    const physics = breakingPhysics(3, (t) => ({ ...t, velocityNed: [200, 0, 0] }));
    const s = setup({ frameRateHz: 400, outputs: {} }, { physics: () => physics });
    const end = await s.session.fly(FLIGHT);
    expect(end).toMatchObject({
      failure: {
        kind: "physics_invalid",
        source: "sanity limits",
        message: "speed 200.0 m/s above 150 m/s",
      },
    });
    expect(s.launcher.firmware?.replies).toHaveLength(3);
  });

  test("physics_invalid: a sensor value would reach the firmware as NaN", async () => {
    const physics = breakingPhysics(2, (t) => ({
      ...t,
      battery: { ...t.battery, voltageV: Number.NaN },
    }));
    const s = setup({ frameRateHz: 400, outputs: {} }, { physics: () => physics });
    const end = await s.session.fly(FLIGHT);
    expect(end).toMatchObject({
      failure: { kind: "physics_invalid", source: "sensors (battery.voltage)" },
    });
    expect(s.launcher.firmware?.replies).toHaveLength(2);
  });

  test("host_error: anything else is still a named failure", async () => {
    const throwing: FirmwareProfile = {
      name: "throwing",
      params: (m) => COPTER_TAILSITTER.params(m),
      outputs: (m) => COPTER_TAILSITTER.outputs(m),
      rc: () => {
        throw new Error("bug in rc()");
      },
    };
    const s = setup({ frameRateHz: 400, outputs: {} }, { profile: throwing });
    const end = await s.session.fly(FLIGHT);
    expect(end).toMatchObject({ failure: { kind: "host_error", message: "bug in rc()" } });
    expect(s.launcher.stops).toBe(1);
  });
});

describe("Session: crash events", () => {
  /** Dropped from 2 m above its resting height with the motors off. */
  const DROP: Flight = {
    ...FLIGHT,
    spawn: { ...XWING_SPAWN, positionNed: [0, 0, -XWING_REST_HEIGHT_M - 2] },
  };

  test("a 2 m drop onto the gear is a crash, with the contact, speed, attitude and motors", async () => {
    const s = setup({ frameRateHz: 400, outputs: {} });
    const end = await s.session.fly(DROP);
    expect(end.kind).toBe("crashed");
    if (end.kind !== "crashed") return;
    const c = end.crash;
    expect(c.contactKind).toBe("gear");
    // Free fall over 2 m: v = √(2·g·h) = √(2 · 9.80665 · 2) = 6.263 m/s, after t = √(2h/g) =
    // 0.639 s. The approach speed is taken from the last state before touchdown, at most one 2.5 ms
    // step earlier: at most g · 2.5 ms = 0.025 m/s slower.
    const touchdown = Math.sqrt(2 * STANDARD_GRAVITY_MPS2 * 2);
    expect(c.impactSpeedMps).toBeLessThanOrEqual(touchdown);
    expect(c.impactSpeedMps).toBeGreaterThan(touchdown - 0.03);
    expect(c.timeS).toBeCloseTo(Math.sqrt((2 * 2) / STANDARD_GRAVITY_MPS2), 2);
    expect(c.attitudeNedFrd).toEqual(s.session.truth?.attitudeNedFrd);
    expect(c.motorsAtFull).toEqual([]);
    expect(c.motorsOff).toEqual(["motor1", "motor2", "motor3", "motor4"]);
    expect(s.states).toEqual(["starting", "waiting_for_firmware", "flying", "crashed"]);
    expect(events(s.log).at(-1)).toMatchObject({
      event: "state",
      state: "crashed",
      crash: { contactKind: "gear" },
    });
    expect(s.launcher.stops).toBe(1);
    s.session.acknowledge();
    expect(s.session.state.kind).toBe("idle");
  });

  test("the thresholds are configurable: with a 10 m/s gear limit the same drop is no crash", async () => {
    let session: Session | undefined;
    const s = setup(
      { frameRateHz: 400, outputs: {} },
      {
        crashThresholds: { gearImpactMps: 10, structureImpactMps: Number.NEGATIVE_INFINITY },
        ...stopAfter(400, () => session as Session),
      },
    );
    session = s.session;
    expect(await session.fly(DROP)).toEqual({ kind: "idle" });
  });
});

describe("Session: pacing", () => {
  test("real-time: 0.5 s of flight takes 0.5 s of wall time", async () => {
    let session: Session | undefined;
    const s = setup(
      { frameRateHz: 400, outputs: {} },
      { pacing: "real-time", ...stopAfter(200, () => session as Session) },
    );
    session = s.session;
    await session.fly(FLIGHT);
    expect(s.clock.t).toBeCloseTo(500, 6);
  });

  test("free-run: no waiting", async () => {
    let session: Session | undefined;
    const s = setup(
      { frameRateHz: 400, outputs: {} },
      stopAfter(200, () => session as Session),
    );
    session = s.session;
    await session.fly(FLIGHT);
    expect(s.clock.sleeps).toEqual([]);
  });

  test("setPacing mid-flight: free-run for 100 frames, then 0.25 s of flight in 0.25 s", async () => {
    let session: Session | undefined;
    const s = setup(
      { frameRateHz: 400, outputs: {} },
      {
        onFrame: () => {
          const f = (session as Session).frames;
          if (f === 100) session?.setPacing("real-time");
          if (f === 200) session?.stop();
        },
      },
    );
    session = s.session;
    await session.fly(FLIGHT);
    // Hand calculation: frames 101..200 are 100 frames of 2.5 ms each.
    expect(s.clock.t).toBeCloseTo(250, 6);
    expect(events(s.log).filter((e) => e.event === "pacing")).toMatchObject([
      { mode: "real-time" },
    ]);
  });
});

describe("Session: flight log", () => {
  test("header, then one line per frame with PWM in, RC out and truth, and the events", async () => {
    let session: Session | undefined;
    const s = setup(
      { frameRateHz: 400, outputs: { motor1: 0.25 }, script: { 3: "reset" } },
      stopAfter(6, () => session as Session),
    );
    session = s.session;
    await session.fly(FLIGHT);
    const records = s.log.records();
    expect(records[0]).toMatchObject({
      type: "header",
      version: 1,
      aircraftHash: "abc123",
      profile: COPTER_TAILSITTER.name,
      params: Object.fromEntries(COPTER_TAILSITTER.params(XWING_TAILSITTER)),
      spawn: JSON.parse(JSON.stringify(XWING_SPAWN)),
      pacing: "free-run",
    });
    expect(records[0]).toHaveProperty("modelHash", expect.stringMatching(/^[0-9a-f]{64}$/));
    const kinds = records
      .slice(1)
      .map((r) => (r.type === "event" ? `${r.event}:${r.state ?? ""}` : r.type));
    expect(kinds).toEqual([
      "state:starting",
      "state:waiting_for_firmware",
      "state:flying",
      "frame",
      "frame",
      "frame",
      "firmware_reset:",
      "frame",
      "frame",
      "frame",
      "state:idle",
    ]);
    const f = frames(s.log);
    expect(f[0]).toMatchObject({ frameCount: 0, actuators: { motor1: 0.25 }, raw: [] });
    expect(f[0]?.rc).toEqual(s.launcher.firmware?.replies[0]?.rc);
    expect(f[0]?.truth.timeS).toBeCloseTo(1 / 400, 12);
    expect(f[0]?.t).toBe(f[0]?.truth.timeS);
  });
});

describe("checkSanity", () => {
  const ok: TruthState = {
    timeS: 0,
    positionNed: [0, 0, 0],
    velocityNed: [0, 0, 0],
    accelerationNed: [0, 0, 0],
    attitudeNedFrd: [1, 0, 0, 0],
    angularRateFrd: [0, 0, 0],
    battery: { stateOfCharge: 1, voltageV: 16.8, currentA: 0 },
  };
  const L = DEFAULT_SANITY_LIMITS;

  test("limits are on the magnitudes, inclusive", () => {
    expect(checkSanity(ok, L)).toBeUndefined();
    // |(90, 120, 0)| = 150: on the limit.
    expect(checkSanity({ ...ok, velocityNed: [90, 120, 0] }, L)).toBeUndefined();
    expect(checkSanity({ ...ok, velocityNed: [90, 120.1, 0] }, L)).toMatch(/^speed 150\.1/);
    // |(120, 160, 0)| = 200.
    expect(checkSanity({ ...ok, angularRateFrd: [120, 160, 0] }, L)).toBeUndefined();
    expect(checkSanity({ ...ok, angularRateFrd: [0, 0, -200.5] }, L)).toMatch(/^angular rate/);
    expect(checkSanity({ ...ok, positionNed: [12_000, 16_000, 0] }, L)).toBeUndefined();
    expect(checkSanity({ ...ok, positionNed: [0, 0, -20_001] }, L)).toMatch(/^distance/);
  });
});
