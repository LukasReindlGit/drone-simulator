import type { ContactPoint } from "@drone-sim/design";
import { describe, expect, test } from "vitest";
import {
  type BodyState,
  contactSource,
  gravity,
  rotorSource,
  STANDARD_ENVIRONMENT,
  STANDARD_GRAVITY_MPS2,
  thrustInAxialFlowN,
} from "./forces.js";
import { IDENTITY_QUAT, quatFromAxisAngle, ZERO3 } from "./math.js";
import { QUAD } from "./test-models.js";

function expectVec(actual: readonly number[], expected: readonly number[], digits = 12) {
  actual.forEach((v, i) => {
    expect(v).toBeCloseTo(expected[i] as number, digits);
  });
}

const LEVEL_AT_REST: BodyState = {
  positionNed: ZERO3,
  velocityNed: ZERO3,
  attitudeNedFrd: IDENTITY_QUAT,
  angularRateFrd: ZERO3,
};

test("gravity is m·g down, with no moment", () => {
  const w = gravity(2).wrench(LEVEL_AT_REST, [], STANDARD_ENVIRONMENT);
  expectVec(w.forceNed, [0, 0, 2 * 9.80665]);
  expectVec(w.momentFrd, [0, 0, 0]);
  expect(STANDARD_GRAVITY_MPS2).toBe(9.80665);
});

describe("rotor", () => {
  // QUAD motor1: front right, CCW (spin +1), thrust up. Arm from the CG [0.1, 0, 0.02] to the
  // rotor [0.2, 0.1, 0] is [0.1, 0.1, -0.02].
  const rotor = QUAD.rotors[0];
  if (rotor === undefined) throw new Error("fixture");
  const source = rotorSource(rotor, 0, QUAD.cgBody);

  test("thrust and moment at command 0.5, by hand", () => {
    const w = source.wrench(LEVEL_AT_REST, [0.5], STANDARD_ENVIRONMENT);
    // T = 4.1 N up: F = [0, 0, -4.1].
    expectVec(w.forceNed, [0, 0, -4.1]);
    // r × F = [0.1·(-4.1) - (-0.02)·0, (-0.02)·0 - 0.1·(-4.1), 0] = [-0.41, 0.41, 0]: front right
    // pushed up rolls left and pitches up. Reaction -spin·Q·a = -1·0.06·[0, 0, -1] = [0, 0, 0.06]:
    // a CCW propeller yaws the airframe clockwise seen from above (positive yaw).
    expectVec(w.momentFrd, [-0.41, 0.41, 0.06]);
  });

  test("the force turns with the body, the moment stays in the body frame", () => {
    const pitchedUp = {
      ...LEVEL_AT_REST,
      attitudeNedFrd: quatFromAxisAngle([0, 1, 0], Math.PI / 2),
    };
    const w = source.wrench(pitchedUp, [0.5], STANDARD_ENVIRONMENT);
    // Body up (-z) points south at 90° pitch.
    expectVec(w.forceNed, [-4.1, 0, 0]);
    expectVec(w.momentFrd, [-0.41, 0.41, 0.06]);
  });

  test("command 0.25 reads the curve between points", () => {
    const w = source.wrench(LEVEL_AT_REST, [0.25], STANDARD_ENVIRONMENT);
    expectVec(w.forceNed, [0, 0, -2.05]);
    // Torque 0.03 N·m, halfway to the 0.06 N·m point.
    expect(w.momentFrd[2]).toBeCloseTo(0.03, 12);
  });
});

describe("thrust in axial flow (momentum theory, #36)", () => {
  // Hand calculation: ρ = 1.25 kg/m³, A = 1/60 m², so 1/(2ρA) = 24 m/kg: in hover vᵢ² = 24·T.
  // Static: T₀ = 1.5 N, vᵢ₀ = √(24·1.5) = 6 m/s, P₀ = 1.5·6 = 9 W.
  // At V = 19/3 m/s and T = 1 N: vᵢ = -19/6 + √((19/6)² + 24) = -19/6 + 35/6 = 8/3 m/s, and
  // T·(V + vᵢ) = 1·(19/3 + 8/3) = 9 W = P₀. So the thrust there is 1 N.
  const area = 1 / 60;
  const rho = 1.25;

  test("1.5 N static is 1 N at 19/3 m/s inflow, by hand", () => {
    expect(thrustInAxialFlowN(1.5, area, rho, 19 / 3)).toBeCloseTo(1, 10);
  });

  test("no inflow, flow from behind, or no thrust: the static value", () => {
    expect(thrustInAxialFlowN(1.5, area, rho, 0)).toBe(1.5);
    expect(thrustInAxialFlowN(1.5, area, rho, -3)).toBe(1.5);
    expect(thrustInAxialFlowN(0, area, rho, 10)).toBe(0);
  });

  test("the thrust falls as the inflow grows", () => {
    const t = [1, 5, 10, 20].map((v) => thrustInAxialFlowN(1.5, area, rho, v));
    for (let i = 1; i < t.length; i++) expect(t[i] as number).toBeLessThan(t[i - 1] as number);
  });

  test("the rotor source uses it with the rotor's speed along its thrust axis", () => {
    const rotor = QUAD.rotors[0];
    if (rotor === undefined) throw new Error("fixture");
    const prop = { ...rotor, propDiameterM: 2 * Math.sqrt(area / Math.PI) };
    const source = rotorSource(prop, 0, QUAD.cgBody);
    // Thrust along body -z (up, level); climbing at 19/3 m/s is NED -z, along the thrust axis.
    const climbing = { ...LEVEL_AT_REST, velocityNed: [0, 0, -19 / 3] as const };
    const env = { ...STANDARD_ENVIRONMENT, airDensityKgPerM3: rho };
    const staticN = -source.wrench(LEVEL_AT_REST, [0.5], env).forceNed[2];
    const expected = thrustInAxialFlowN(staticN, area, rho, 19 / 3);
    expect(-source.wrench(climbing, [0.5], env).forceNed[2]).toBeCloseTo(expected, 12);
    expect(expected).toBeLessThan(staticN);
  });
});

describe("ground contact", () => {
  // One leg 0.1 m below a CG at the datum.
  const leg: ContactPoint = {
    kind: "gear",
    positionBody: [0, 0, 0.1],
    stiffnessNPerM: 2000,
    dampingNsPerM: 30,
    frictionCoefficient: 0.5,
  };
  const source = contactSource(leg, 0, [0, 0, 0]);
  const at = (down: number, velocityNed = ZERO3, angularRateFrd = ZERO3): BodyState => ({
    positionNed: [0, 0, down],
    velocityNed,
    attitudeNedFrd: IDENTITY_QUAT,
    angularRateFrd,
  });

  test("spring, damper and sliding friction, by hand", () => {
    // 1 cm into the ground, sinking at 0.1 m/s: N = 2000·0.01 + 30·0.1 = 23 N.
    // Sliding north at 1 m/s: friction μ·N = 11.5 N south.
    const w = source.wrench(at(-0.09, [1, 0, 0.1]), [], STANDARD_ENVIRONMENT);
    expectVec(w.forceNed, [-11.5, 0, -23]);
    // r × F = [0, 0, 0.1] × [-11.5, 0, -23] = [0, -1.15, 0]: friction at the feet tips the nose down.
    expectVec(w.momentFrd, [0, -1.15, 0]);
  });

  test("the point's velocity includes ω × r", () => {
    // Pitching up at 1 rad/s moves a point 0.1 m below the CG forward at 0.1 m/s.
    // N = 2000·0.01 = 20 N, so friction is μ·N = 10 N south.
    const w = source.wrench(at(-0.09, ZERO3, [0, 1, 0]), [], STANDARD_ENVIRONMENT);
    expectVec(w.forceNed, [-10, 0, -20]);
  });

  test("friction ramps down below the stiction tolerance", () => {
    // 0.005 m/s is half the 0.01 m/s tolerance: half of μ·N = 5 N.
    const w = source.wrench(at(-0.09, [0.005, 0, 0]), [], STANDARD_ENVIRONMENT);
    expectVec(w.forceNed, [-5, 0, -20]);
  });

  test("the ground never pulls", () => {
    // Rising at 1 m/s: 2000·0.01 - 30·1 = -10 N would pull, so the force is zero.
    const rising = source.wrench(at(-0.09, [0, 0, -1]), [], STANDARD_ENVIRONMENT);
    expectVec(rising.forceNed, [0, 0, 0]);
    const above = source.wrench(at(-0.2), [], STANDARD_ENVIRONMENT);
    expectVec(above.forceNed, [0, 0, 0]);
    expectVec(above.momentFrd, [0, 0, 0]);
  });
});
