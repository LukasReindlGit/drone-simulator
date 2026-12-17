import type { SimModel, Vec3 } from "@drone-sim/design";
import { describe, expect, test } from "vitest";
import { type Environment, STANDARD_ENVIRONMENT, STANDARD_GRAVITY_MPS2 } from "./forces.js";
import { quatFromAxisAngle, rotate } from "./math.js";
import {
  type ActuatorCommands,
  checkSimModel,
  type InitialState,
  PhysicsInvalidError,
  RigidBodyPhysics,
  type TruthState,
} from "./rigid-body.js";
import { QUAD, QUAD_HOVER_COMMAND, QUAD_TOUCHDOWN_DOWN_M, TAILSITTER } from "./test-models.js";

const g = STANDARD_GRAVITY_MPS2;
const NO_GRAVITY: Environment = { gravityMps2: 0 };
/** Well clear of the ground. */
const UP_HIGH: Vec3 = [0, 0, -10];
const PITCH_UP_90 = quatFromAxisAngle([0, 1, 0], Math.PI / 2);

function expectVec(actual: readonly number[], expected: readonly number[], digits = 9) {
  expect(actual.length).toBe(expected.length);
  actual.forEach((v, i) => {
    expect(v).toBeCloseTo(expected[i] as number, digits);
  });
}

function allMotors(c: number): ActuatorCommands {
  return { motor1: c, motor2: c, motor3: c, motor4: c };
}

/** Runs `seconds` at `rateHz` with fixed commands; returns every state, the last one last. */
function run(
  model: SimModel,
  initial: InitialState,
  seconds: number,
  cmd: ActuatorCommands,
  { rateHz = 1200, env = STANDARD_ENVIRONMENT }: { rateHz?: number; env?: Environment } = {},
): TruthState[] {
  const physics = new RigidBodyPhysics(model);
  const states = [physics.reset(initial, env)];
  const steps = Math.round(seconds * rateHz);
  for (let i = 0; i < steps; i++) states.push(physics.step(1 / rateHz, cmd, env));
  return states;
}

function last(states: TruthState[]): TruthState {
  const s = states.at(-1);
  if (s === undefined) throw new Error("no states");
  return s;
}

describe("free fall", () => {
  test("falls g·t²/2 in t, at velocity g·t", () => {
    const s = last(run(QUAD, { positionNed: [0, 0, -100] }, 2, {}));
    expect(s.timeS).toBeCloseTo(2, 12);
    // 2 s: g·t²/2 = 19.6133 m, g·t = 19.6133 m/s. RK4 is exact for a constant acceleration.
    expectVec(s.positionNed, [0, 0, -100 + (g * 2 * 2) / 2]);
    expectVec(s.velocityNed, [0, 0, g * 2]);
    expectVec(s.accelerationNed, [0, 0, g]);
    expectVec(s.attitudeNedFrd, [1, 0, 0, 0], 12);
  });
});

describe("rotors", () => {
  test("at the hover command, thrust equals weight", () => {
    // Hand calculation: each rotor carries m·g/4 = 2.4516625 N; on the curve segment
    // (0, 0)-(0.5, 4.1 N) that is the command 2.4516625 / 8.2 = 0.298983...
    expect(QUAD_HOVER_COMMAND).toBeCloseTo(0.29898323, 8);
    const states = run(QUAD, { positionNed: [0, 0, -10] }, 5, allMotors(QUAD_HOVER_COMMAND));
    for (const s of states.slice(1)) {
      expectVec(s.accelerationNed, [0, 0, 0], 12);
    }
    const s = last(states);
    expectVec(s.positionNed, [0, 0, -10]);
    expectVec(s.velocityNed, [0, 0, 0]);
    // The two CW and two CCW propellers cancel each other's torque: no rotation.
    expectVec(s.angularRateFrd, [0, 0, 0], 12);
    expectVec(s.attitudeNedFrd, [1, 0, 0, 0], 12);
  });

  test("full throttle accelerates up at 4·T_max/m - g", () => {
    // 4·9.8 N / 1 kg - g = 29.38335 m/s² up.
    const s = last(run(QUAD, { positionNed: [0, 0, -10] }, 0.01, allMotors(1)));
    expectVec(s.accelerationNed, [0, 0, -(4 * 9.8 - g)]);
  });

  test("the reaction torque of two CCW propellers yaws the body, Q/I_zz", () => {
    // motor1 and motor2 (CCW, diagonal) at 0.5: their thrust moments cancel, their reactions add up
    // to 2·0.06 = 0.12 N·m about +z. ω̇_z = 0.12 / 0.02 = 6 rad/s²; after 0.5 s, 3 rad/s.
    const s = last(
      run(QUAD, { positionNed: UP_HIGH }, 0.5, { motor1: 0.5, motor2: 0.5 }, { env: NO_GRAVITY }),
    );
    expectVec(s.angularRateFrd, [0, 0, 3]);
  });

  test("commands are clamped to 0..1 and missing ones are 0", () => {
    const a = last(run(QUAD, { positionNed: [0, 0, -10] }, 0.1, allMotors(1)));
    const b = last(run(QUAD, { positionNed: [0, 0, -10] }, 0.1, allMotors(7)));
    expect(b).toEqual(a);
    const off = last(run(QUAD, { positionNed: [0, 0, -10] }, 0.1, { motor1: -3 }));
    const none = last(run(QUAD, { positionNed: [0, 0, -10] }, 0.1, { servo9: 0.5 }));
    expect(off).toEqual(none);
    expectVec(off.accelerationNed, [0, 0, g]);
  });

  test("a non-finite command is rejected", () => {
    const physics = new RigidBodyPhysics(QUAD);
    physics.reset({}, STANDARD_ENVIRONMENT);
    expect(() => physics.step(1 / 1200, { motor1: Number.NaN }, STANDARD_ENVIRONMENT)).toThrow(
      /motor1/,
    );
  });
});

describe("rigid body rotation", () => {
  test("Euler's equation: gyroscopic coupling ω × I·ω, by hand", () => {
    // ω = [1, 0, 1] rad/s, I = diag(0.01, 0.012, 0.02), no torque:
    // I·ω = [0.01, 0, 0.02]; ω × I·ω = [0, -0.01, 0]; ω̇ = I⁻¹·[0, 0.01, 0] = [0, 0.8333, 0].
    const dt = 1e-6;
    const physics = new RigidBodyPhysics(QUAD);
    physics.reset({ positionNed: UP_HIGH, angularRateFrd: [1, 0, 1] }, NO_GRAVITY);
    const s = physics.step(dt, {}, NO_GRAVITY);
    expect(s.angularRateFrd[1] / dt).toBeCloseTo(0.01 / 0.012, 5);
  });

  test("torque-free: rotational kinetic energy and angular momentum are kept", () => {
    const w0: Vec3 = [1, 0.5, 2];
    const states = run(
      QUAD,
      { positionNed: UP_HIGH, angularRateFrd: w0 },
      10,
      {},
      {
        env: NO_GRAVITY,
      },
    );
    const I = [0.01, 0.012, 0.02] as const;
    const energy = (w: Vec3) => (I[0] * w[0] ** 2 + I[1] * w[1] ** 2 + I[2] * w[2] ** 2) / 2;
    const momentumNed = (s: TruthState) => {
      const w = s.angularRateFrd;
      return rotate(s.attitudeNedFrd, [I[0] * w[0], I[1] * w[1], I[2] * w[2]]);
    };
    const first = states[0] as TruthState;
    const end = last(states);
    expect(energy(end.angularRateFrd)).toBeCloseTo(energy(w0), 9);
    expectVec(momentumNed(end), momentumNed(first), 9);
  });
});

describe("quaternion attitude through 90° pitch", () => {
  test("a constant pitch rate passes 90° and 180° cleanly", () => {
    // π/2 rad/s for 1 s: exactly 90° nose up, body forward pointing up.
    const physics = new RigidBodyPhysics(QUAD);
    physics.reset({ positionNed: UP_HIGH, angularRateFrd: [0, Math.PI / 2, 0] }, NO_GRAVITY);
    let s: TruthState | undefined;
    for (let i = 0; i < 1200; i++) s = physics.step(1 / 1200, {}, NO_GRAVITY);
    if (s === undefined) throw new Error("no step");
    expectVec(s.attitudeNedFrd, PITCH_UP_90);
    expectVec(rotate(s.attitudeNedFrd, [1, 0, 0]), [0, 0, -1]);
    for (let i = 0; i < 1200; i++) s = physics.step(1 / 1200, {}, NO_GRAVITY);
    // 180°: on its back, facing south.
    expectVec(rotate(s.attitudeNedFrd, [1, 0, 0]), [-1, 0, 0]);
    expectVec(rotate(s.attitudeNedFrd, [0, 0, 1]), [0, 0, -1]);
  });

  test("standing at 90° pitch, a roll rate turns the body about the vertical", () => {
    // Body x points up. ω = [1, 0, 0] rad/s for 1 s turns the body 1 rad about up (right-handed
    // about up = counterclockwise seen from above): body right goes from east to [sin 1, cos 1, 0].
    // Euler angles are singular here; the quaternion is not.
    const s = last(
      run(
        QUAD,
        { positionNed: UP_HIGH, attitudeNedFrd: PITCH_UP_90, angularRateFrd: [1, 0, 0] },
        1,
        {},
        {
          env: NO_GRAVITY,
        },
      ),
    );
    expectVec(rotate(s.attitudeNedFrd, [1, 0, 0]), [0, 0, -1]);
    expectVec(rotate(s.attitudeNedFrd, [0, 1, 0]), [Math.sin(1), Math.cos(1), 0]);
  });

  test("a tailsitter hovers at 90° pitch on thrust along body x", () => {
    const states = run(
      TAILSITTER,
      { positionNed: [0, 0, -10], attitudeNedFrd: PITCH_UP_90 },
      5,
      allMotors(QUAD_HOVER_COMMAND),
    );
    const s = last(states);
    expectVec(s.accelerationNed, [0, 0, 0], 12);
    expectVec(s.positionNed, [0, 0, -10]);
    expectVec(s.angularRateFrd, [0, 0, 0], 12);
    expectVec(s.attitudeNedFrd, PITCH_UP_90, 12);
  });
});

describe("ground contact", () => {
  // Static deflection by hand: four legs of 2000 N/m carry m·g: d = 9.80665 / 8000 m.
  const restingDown = QUAD_TOUCHDOWN_DOWN_M + g / 8000;

  for (const rateHz of [400, 1200]) {
    test(`dropped from 5 mm, the quad comes to rest on its legs (${rateHz} Hz)`, () => {
      const states = run(
        QUAD,
        { positionNed: [0, 0, QUAD_TOUCHDOWN_DOWN_M - 0.005] },
        10,
        {},
        {
          rateHz,
        },
      );
      const s = last(states);
      expectVec(s.positionNed, [0, 0, restingDown]);
      expectVec(s.velocityNed, [0, 0, 0]);
      expectVec(s.accelerationNed, [0, 0, 0]);
      expectVec(s.angularRateFrd, [0, 0, 0]);
      expectVec(s.attitudeNedFrd, [1, 0, 0, 0]);
      // Stable, not just passing through: the whole last 5 s stays put.
      for (const t of states.slice(states.length / 2)) {
        expect(Math.abs(t.positionNed[2] - restingDown)).toBeLessThan(1e-9);
        expect(Math.hypot(...t.velocityNed)).toBeLessThan(1e-9);
      }
    });
  }

  test("a tailsitter stands on its tail at 90° pitch", () => {
    // Tail legs 0.1 m behind the CG: touchdown at 0.1 m, plus the same static deflection.
    const s = last(
      run(TAILSITTER, { positionNed: [0, 0, -0.1], attitudeNedFrd: PITCH_UP_90 }, 10, {}),
    );
    // The touchdown transient shifts it by about 0.1 µm, then it stays put.
    expectVec(s.positionNed, [0, 0, -0.1 + g / 8000], 6);
    expectVec(s.velocityNed, [0, 0, 0]);
    expectVec(s.angularRateFrd, [0, 0, 0]);
    expectVec(s.attitudeNedFrd, PITCH_UP_90);
  });

  test("sliding friction stops a 1 m/s slide in about v²/(2·μ·g)", () => {
    // μ = 0.5: deceleration μ·g = 4.903 m/s², stopping distance 1 / 9.80665 = 0.102 m. The hand
    // calculation ignores the small pitch-and-bounce transient of the legs and the regularized
    // friction below 0.01 m/s; together they move the stop by well under 5 mm.
    const s = last(run(QUAD, { positionNed: [0, 0, restingDown], velocityNed: [1, 0, 0] }, 2, {}));
    expect(Math.abs(s.positionNed[0] - 1 / (2 * 0.5 * g))).toBeLessThan(0.005);
    expect(Math.abs(s.velocityNed[0])).toBeLessThan(1e-3);
  });
});

describe("battery", () => {
  test("hovering drains the battery and sags the voltage, by hand", () => {
    // Per motor at the hover command: 4 A·(0.298983 / 0.5) = 2.391866 A; four: 9.567466 A.
    // 60 s from 1.5 Ah: SoC = 1 - 9.567466·60 / 5400 = 0.893695.
    // U = U_OC(0.893695) - I·R = 14.4 + 1.8·(0.793695 / 0.8) - 9.567466·0.04 = 15.799115 V.
    const current = 4 * 4 * (QUAD_HOVER_COMMAND / 0.5);
    const soc = 1 - (current * 60) / 5400;
    const s = last(run(QUAD, { positionNed: [0, 0, -10] }, 60, allMotors(QUAD_HOVER_COMMAND)));
    expect(s.battery.currentA).toBeCloseTo(current, 12);
    expect(s.battery.stateOfCharge).toBeCloseTo(soc, 9);
    expect(s.battery.voltageV).toBeCloseTo(14.4 + (1.8 * (soc - 0.1)) / 0.8 - current * 0.04, 9);
  });

  test("at rest with motors off the battery shows its open-circuit voltage", () => {
    const physics = new RigidBodyPhysics(QUAD);
    const s = physics.reset({ stateOfCharge: 0.5 }, STANDARD_ENVIRONMENT);
    expect(s.battery).toEqual({ stateOfCharge: 0.5, voltageV: 15.3, currentA: 0 });
  });

  test("an empty battery stops the motors", () => {
    // 1e-6 of 5400 C lasts a few milliseconds at full throttle; after that the quad falls.
    const s = last(run(QUAD, { positionNed: [0, 0, -10], stateOfCharge: 1e-6 }, 0.1, allMotors(1)));
    expect(s.battery.stateOfCharge).toBe(0);
    expect(s.battery.currentA).toBe(0);
    expect(s.battery.voltageV).toBe(13.2);
    expectVec(s.accelerationNed, [0, 0, g]);
  });
});

describe("determinism", () => {
  const script = (i: number): ActuatorCommands => ({
    motor1: 0.35 + 0.05 * Math.sin(i / 50),
    motor2: 0.36,
    motor3: 0.34 + 0.05 * Math.cos(i / 70),
    motor4: i % 600 < 300 ? 0.36 : 0.34,
  });
  const flight = (physics: RigidBodyPhysics) => {
    const states = [physics.reset({ positionNed: [0, 0, -0.07] }, STANDARD_ENVIRONMENT)];
    for (let i = 0; i < 3600; i++) {
      states.push(physics.step(1 / 1200, script(i), STANDARD_ENVIRONMENT));
    }
    return states;
  };

  test("two runs are identical", () => {
    const a = flight(new RigidBodyPhysics(QUAD));
    const b = flight(new RigidBodyPhysics(QUAD));
    // The flight leaves the ground and turns, so this covers every force source.
    expect(Math.min(...a.map((s) => s.positionNed[2]))).toBeLessThan(-0.5);
    expect(Math.max(...a.map((s) => Math.abs(s.angularRateFrd[2])))).toBeGreaterThan(0.1);
    expect(b).toStrictEqual(a);
  });

  test("reset starts the same run again", () => {
    const physics = new RigidBodyPhysics(QUAD);
    const a = flight(physics);
    expect(flight(physics)).toStrictEqual(a);
  });
});

describe("contract checks", () => {
  test("step before reset is an error", () => {
    expect(() => new RigidBodyPhysics(QUAD).step(0.01, {}, STANDARD_ENVIRONMENT)).toThrow(/reset/);
  });

  test("a bad step size is rejected", () => {
    const physics = new RigidBodyPhysics(QUAD);
    physics.reset({}, STANDARD_ENVIRONMENT);
    expect(() => physics.step(0, {}, STANDARD_ENVIRONMENT)).toThrow(RangeError);
    expect(() => physics.step(Number.NaN, {}, STANDARD_ENVIRONMENT)).toThrow(RangeError);
  });

  test("a non-finite state is physics_invalid", () => {
    const physics = new RigidBodyPhysics(QUAD);
    expect(() =>
      physics.reset({ velocityNed: [Number.POSITIVE_INFINITY, 0, 0] }, STANDARD_ENVIRONMENT),
    ).toThrow(PhysicsInvalidError);
  });

  test("a non-finite force names its source", () => {
    const physics = new RigidBodyPhysics(QUAD);
    physics.reset({ positionNed: [0, 0, -10] }, STANDARD_ENVIRONMENT);
    const bad = { gravityMps2: Number.NaN };
    expect(() => physics.step(0.01, {}, bad)).toThrow(
      expect.objectContaining({ name: "PhysicsInvalidError", source: "gravity" }),
    );
  });

  test("invalid models are rejected with the path of the bad value", () => {
    const rotor = QUAD.rotors[0];
    if (rotor === undefined) throw new Error("fixture");
    expect(() => checkSimModel(QUAD)).not.toThrow();
    expect(() => checkSimModel({ ...QUAD, massKg: 0 })).toThrow(/massKg/);
    expect(() =>
      checkSimModel({
        ...QUAD,
        inertiaBody: [
          [0.01, 0.001, 0],
          [0, 0.012, 0],
          [0, 0, 0.02],
        ],
      }),
    ).toThrow(/symmetric/);
    expect(() =>
      checkSimModel({
        ...QUAD,
        inertiaBody: [
          [0.01, 0, 0],
          [0, -0.012, 0],
          [0, 0, 0.02],
        ],
      }),
    ).toThrow(/positive definite/);
    expect(() =>
      checkSimModel({ ...QUAD, rotors: [{ ...rotor, thrustAxisBody: [0, 0, -2] }] }),
    ).toThrow(/rotors\[0\]\.thrustAxisBody/);
    expect(() =>
      checkSimModel({
        ...QUAD,
        rotors: [
          {
            ...rotor,
            thrustCurveN: [
              [0, 0],
              [0, 1],
            ],
          },
        ],
      }),
    ).toThrow(/rotors\[0\]\.thrustCurveN\[1\]/);
    expect(() => checkSimModel({ ...QUAD, battery: { ...QUAD.battery, capacityAh: 0 } })).toThrow(
      /battery\.capacityAh/,
    );
  });
});
