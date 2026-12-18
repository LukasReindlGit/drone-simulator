import type { FlapActuator, SimModel, Vec3 } from "@drone-sim/physics";
import { describe, expect, test } from "vitest";
import { COPTER_TAILSITTER, controlAuthority, rateGains } from "./copter-tailsitter.js";
import { pwmToActuators, validateOutputMap } from "./outputs.js";
import {
  type CopterOutputs,
  checkXTailFlaps,
  dspoilerOutputs,
  flapCommands,
  flapMoment,
  flapTorquePerOutput,
} from "./x-tail-flaps.js";

const s = Math.SQRT1_2;
const DEG = Math.PI / 180;

/** The X arms as (sign of y, sign of z), in the template's order (flap1..4, motor1..4). */
const ARMS = [
  [1, 1],
  [-1, -1],
  [-1, 1],
  [1, -1],
] as const;
const SPIN = [1, 1, -1, -1] as const;

/**
 * A 2.5 kg double-X tailsitter, CG at x = -0.1: four motors at the tips of a tail X at x = -0.3,
 * 0.1 m from the axis in y and z, 10 N each at full command, each blowing over the arm behind it;
 * a flap on each arm (35 % chord, ±25°).
 */
const MODEL: SimModel = {
  massKg: 2.5,
  cgBody: [-0.1, 0, 0],
  inertiaBody: [
    [0.01, 0, 0],
    [0, 0.02, 0],
    [0, 0, 0.02],
  ],
  rotors: ARMS.map(([y, z], i) => ({
    actuatorId: `motor${i + 1}`,
    positionBody: [-0.3, 0.1 * y, 0.1 * z] as Vec3,
    thrustAxisBody: [1, 0, 0] as Vec3,
    spin: SPIN[i] ?? 1,
    thrustCurveN: [
      [0, 0],
      [1, 10],
    ],
    torqueCurveNm: [
      [0, 0],
      [1, 0.1],
    ],
    currentCurveA: [
      [0, 0],
      [1, 10],
    ],
    propDiameterM: 0.1,
  })),
  contacts: [],
  battery: {
    capacityAh: 1,
    openCircuitVoltageV: [
      [0, 14],
      [1, 16],
    ],
    internalResistanceOhm: 0.01,
  },
  flaps: ARMS.map(
    ([y, z], i): FlapActuator => ({
      actuatorId: `flap${i + 1}`,
      hingeAxisBody: [0, y * s, z * s],
      chordAxisBody: [-1, 0, 0],
      forcePointBody: [-0.33, 0.07 * y, 0.07 * z],
      panelAreaM2: 0.004,
      panelChordM: 0.06,
      aspectRatio: 2.3,
      chordFraction: 0.35,
      minDeflectionRad: -25 * DEG,
      maxDeflectionRad: 25 * DEG,
      rateRadPerS: 10,
      washed: [
        {
          rotor: i,
          areaM2: 0.003,
          centroidBody: [-0.33, 0.07 * y, 0.07 * z],
          distanceM: 0.03,
          velocityRatio: 1.3,
        },
      ],
    }),
  ),
};

const { flaps: _flaps, ...WITHOUT_FLAPS } = MODEL;

const only = (axis: keyof CopterOutputs, u: number): CopterOutputs => ({
  roll: 0,
  pitch: 0,
  yaw: 0,
  [axis]: u,
});

describe("ArduPlane's surface chain in a tailsitter's VTOL mode", () => {
  test("differential spoiler outputs by hand", () => {
    // Copter roll (the aircraft's yaw) 0.2 → rudder 0.2: right outer +0.2, right inner -0.2.
    expect(dspoilerOutputs(only("roll", 0.2))).toEqual({
      dspoilerLeft1: 0,
      dspoilerLeft2: 0,
      dspoilerRight1: 0.2,
      dspoilerRight2: -0.2,
    });
    // Negative rudder goes to the left side: outer -(-0.2), inner -0.2.
    expect(dspoilerOutputs(only("roll", -0.2))).toEqual({
      dspoilerLeft1: 0.2,
      dspoilerLeft2: -0.2,
      dspoilerRight1: 0,
      dspoilerRight2: 0,
    });
    // Copter pitch 0.2 → elevator 0.2, each elevon 0.5 · 0.2 = 0.1 on all four.
    const pitch = dspoilerOutputs(only("pitch", 0.2));
    expect(Object.values(pitch).every((x) => Math.abs(x - 0.1) < 1e-12)).toBe(true);
    // Copter yaw 0.2 → aileron -0.2: left 0.5 · (0 + 0.2) = 0.1, right 0.5 · (0 - 0.2) = -0.1.
    const yaw = dspoilerOutputs(only("yaw", 0.2));
    expect(yaw.dspoilerLeft1).toBeCloseTo(0.1, 12);
    expect(yaw.dspoilerLeft2).toBeCloseTo(0.1, 12);
    expect(yaw.dspoilerRight1).toBeCloseTo(-0.1, 12);
    expect(yaw.dspoilerRight2).toBeCloseTo(-0.1, 12);
    // Limited to ±SERVO_MAX.
    expect(dspoilerOutputs(only("roll", 3)).dspoilerRight1).toBe(1);
  });
});

describe("X-tail mixing against the physics' flap force", () => {
  // The copter frame's roll, pitch and yaw axes are body z, y and -x.
  const onAxis = (m: Vec3): CopterOutputs => ({ roll: m[2], pitch: m[1], yaw: -m[0] });

  test.each([
    ["roll", 10],
    ["pitch", 10],
    ["yaw", 10],
    ["roll", 0],
    ["pitch", 0],
    ["yaw", 0],
  ] as const)(
    "a %s output turns the aircraft that way and no other (forward flight at %d m/s, hover otherwise)",
    (axis, speed) => {
      // Forward flight: motors off, 10 m/s along the nose. Hover: still air, motors at 0.5.
      const velocity: Vec3 = [speed, 0, 0];
      const motor = speed === 0 ? 0.5 : 0;
      const m = onAxis(flapMoment(MODEL, flapCommands(only(axis, 0.2)), velocity, motor));
      expect(m[axis]).toBeGreaterThan(0);
      for (const other of ["roll", "pitch", "yaw"] as const) {
        if (other !== axis) expect(Math.abs(m[other])).toBeLessThan(1e-9 * m[axis]);
      }
      // The opposite output turns it the other way.
      const back = onAxis(flapMoment(MODEL, flapCommands(only(axis, -0.2)), velocity, motor));
      expect(back[axis]).toBeCloseTo(-m[axis], 12);
    },
  );

  test("the authority at hover: the flaps' moment per unit of output, positive on every axis", () => {
    const t = flapTorquePerOutput(MODEL, 0.5);
    expect(t.roll).toBeGreaterThan(0);
    expect(t.pitch).toBeGreaterThan(0);
    expect(t.yaw).toBeGreaterThan(0);
    // Without wash (motors off) and still air there is nothing.
    expect(flapTorquePerOutput(MODEL, 0)).toEqual({ roll: 0, pitch: 0, yaw: 0 });
  });

  test("the flaps add to the control authority, so the rate gains come down", () => {
    const withFlaps = controlAuthority(MODEL);
    const without = controlAuthority(WITHOUT_FLAPS);
    for (const axis of ["roll", "pitch", "yaw"] as const) {
      expect(withFlaps[axis]).toBeGreaterThan(without[axis]);
      expect(rateGains(MODEL)[axis].p).toBeLessThan(rateGains(WITHOUT_FLAPS)[axis].p);
    }
  });
});

describe("the profile with flaps", () => {
  test("SERVO1..4 drive the flaps through the differential spoilers", () => {
    const p = COPTER_TAILSITTER.params(MODEL);
    expect([1, 2, 3, 4].map((ch) => p.get(`SERVO${ch}_FUNCTION`))).toEqual([17, 86, 16, 87]);
    expect([1, 2, 3, 4].map((ch) => p.get(`SERVO${ch}_REVERSED`))).toEqual([1, 0, 0, 1]);
    expect(p.get("DSPOILER_OPTS")).toBe(3);
    expect(p.get("MIXING_GAIN")).toBe(0.5);
    expect([5, 6, 7, 8].map((ch) => p.get(`SERVO${ch}_FUNCTION`))).toEqual([33, 34, 35, 36]);
    // Without flaps nothing changes on SERVO1..4.
    const q = COPTER_TAILSITTER.params(WITHOUT_FLAPS);
    expect([1, 2, 3, 4].map((ch) => q.get(`SERVO${ch}_FUNCTION`))).toEqual([0, 0, 0, 0]);
    expect(q.has("DSPOILER_OPTS")).toBe(false);
  });

  test("the output map reads the flaps' PWM as commands -1..1", () => {
    const map = COPTER_TAILSITTER.outputs(MODEL);
    validateOutputMap(map);
    const pwm = [2000, 1250, 1500, 1000, 1000, 1000, 1000, 1000];
    expect(pwmToActuators(pwm, map)).toEqual({
      flap1: 1,
      flap2: -0.5,
      flap3: 0,
      flap4: -1,
      motor1: 0,
      motor2: 0,
      motor3: 0,
      motor4: 0,
    });
    expect(COPTER_TAILSITTER.outputs(WITHOUT_FLAPS).map((c) => c.actuator)).toEqual([
      "motor1",
      "motor2",
      "motor3",
      "motor4",
    ]);
  });

  test("refuses flaps that are not an X tail behind the CG", () => {
    const flaps = MODEL.flaps ?? [];
    expect(() => checkXTailFlaps({ ...MODEL, flaps: flaps.slice(0, 3) })).toThrow(
      "expected 4 flaps",
    );
    const swapped = flaps.map((f, i) =>
      i === 0 ? { ...f, actuatorId: "flap2" } : i === 1 ? { ...f, actuatorId: "flap1" } : f,
    );
    expect(() => checkXTailFlaps({ ...MODEL, flaps: swapped })).toThrow(
      "flap1: must be behind the CG at body +y, +z",
    );
    const ahead = flaps.map((f) => ({ ...f, forcePointBody: [0, 0.07, 0.07] as Vec3 }));
    expect(() => COPTER_TAILSITTER.params({ ...MODEL, flaps: ahead })).toThrow("behind the CG");
  });
});
