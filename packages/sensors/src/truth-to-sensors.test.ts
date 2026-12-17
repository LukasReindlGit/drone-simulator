import type { SimModel } from "@drone-sim/design";
import {
  quatFromAxisAngle,
  RigidBodyPhysics,
  STANDARD_ENVIRONMENT,
  STANDARD_GRAVITY_MPS2,
  type TruthState,
} from "@drone-sim/physics";
import { describe, expect, test } from "vitest";
import { toSensorFrame } from "./index.js";

const g = STANDARD_GRAVITY_MPS2;

function expectVec(actual: readonly number[], expected: readonly number[], digits = 9) {
  expect(actual.length).toBe(expected.length);
  actual.forEach((v, i) => {
    expect(v).toBeCloseTo(expected[i] as number, digits);
  });
}

/** A 1 kg box with one motor thrusting along body x. */
const BOX: SimModel = {
  massKg: 1,
  cgBody: [0, 0, 0],
  inertiaBody: [
    [0.01, 0, 0],
    [0, 0.01, 0],
    [0, 0, 0.01],
  ],
  rotors: [
    {
      actuatorId: "motor1",
      positionBody: [0, 0, 0],
      thrustAxisBody: [1, 0, 0],
      spin: 1,
      thrustCurveN: [
        [0, 0],
        [1, 20],
      ],
      torqueCurveNm: [
        [0, 0],
        [1, 0],
      ],
      currentCurveA: [
        [0, 0],
        [1, 10],
      ],
    },
  ],
  // The eight corners of a 0.1 m cube around the CG, so it can rest on its bottom or on its back.
  contacts: [-0.05, 0.05]
    .flatMap((x) => [-0.05, 0.05].flatMap((y) => [-0.05, 0.05].map((z) => [x, y, z] as const)))
    .map((positionBody) => ({
      kind: "gear" as const,
      positionBody,
      stiffnessNPerM: 2000,
      dampingNsPerM: 30,
      frictionCoefficient: 0.5,
    })),
  battery: {
    capacityAh: 1,
    openCircuitVoltageV: [
      [0, 10],
      [1, 12],
    ],
    internalResistanceOhm: 0.1,
  },
};

function settle(initial: Parameters<RigidBodyPhysics["reset"]>[0]): TruthState {
  const physics = new RigidBodyPhysics(BOX);
  let s = physics.reset(initial, STANDARD_ENVIRONMENT);
  for (let i = 0; i < 6000; i++) s = physics.step(1 / 1200, {}, STANDARD_ENVIRONMENT);
  return s;
}

describe("accelerometer: specific force in FRD", () => {
  test("at rest, level on the ground, it reads -g on z", () => {
    const frame = toSensorFrame(settle({ positionNed: [0, 0, -0.05] }), STANDARD_ENVIRONMENT);
    expectVec(frame.accelFrd, [0, 0, -g]);
    expectVec(frame.gyroFrd, [0, 0, 0]);
  });

  test("at rest at 90° pitch (nose up), it reads +g on x", () => {
    // Body x points up, and the ground pushes up.
    const pitchedUp = quatFromAxisAngle([0, 1, 0], Math.PI / 2);
    const frame = toSensorFrame(
      settle({ positionNed: [0, 0, -0.05], attitudeNedFrd: pitchedUp }),
      STANDARD_ENVIRONMENT,
    );
    expectVec(frame.accelFrd, [g, 0, 0]);
  });

  test("in free fall, it reads zero", () => {
    const physics = new RigidBodyPhysics(BOX);
    physics.reset({ positionNed: [0, 0, -10] }, STANDARD_ENVIRONMENT);
    const s = physics.step(0.01, {}, STANDARD_ENVIRONMENT);
    expectVec(toSensorFrame(s, STANDARD_ENVIRONMENT).accelFrd, [0, 0, 0]);
  });

  test("thrust along body x reads as T/m on x, whatever the attitude", () => {
    // 10 N on 1 kg: the accelerometer feels 10 m/s² along the thrust, gravity or not.
    const yawed = quatFromAxisAngle([0, 0, 1], 0.7);
    const physics = new RigidBodyPhysics(BOX);
    physics.reset({ positionNed: [0, 0, -10], attitudeNedFrd: yawed }, STANDARD_ENVIRONMENT);
    const s = physics.step(0.001, { motor1: 0.5 }, STANDARD_ENVIRONMENT);
    expectVec(toSensorFrame(s, STANDARD_ENVIRONMENT).accelFrd, [10, 0, 0]);
  });

  test("a hand-made truth state: north acceleration seen by a body yawed east", () => {
    // Yaw +90°: body x points east, body y south, so north is -y in the body.
    // f_NED = a - g·down = [1, 0, -g]; in FRD: [0, -1, -g].
    const truth: TruthState = {
      timeS: 1.5,
      positionNed: [1, 2, -3],
      velocityNed: [4, 5, 6],
      accelerationNed: [1, 0, 0],
      attitudeNedFrd: quatFromAxisAngle([0, 0, 1], Math.PI / 2),
      angularRateFrd: [0.1, 0.2, 0.3],
      battery: { stateOfCharge: 0.4, voltageV: 11.1, currentA: 7 },
    };
    const frame = toSensorFrame(truth, STANDARD_ENVIRONMENT);
    expectVec(frame.accelFrd, [0, -1, -g], 12);
    expect(frame.timeS).toBe(1.5);
    expect(frame.positionNed).toEqual([1, 2, -3]);
    expect(frame.velocityNed).toEqual([4, 5, 6]);
    expect(frame.gyroFrd).toEqual([0.1, 0.2, 0.3]);
    expect(frame.attitudeNedFrd).toEqual(truth.attitudeNedFrd);
    expect(frame.battery).toEqual({ voltageV: 11.1, currentA: 7 });
  });
});
