import type { FlapActuator, Rotor, SimModel } from "@drone-sim/design";
import { describe, expect, test } from "vitest";
import {
  commandedDeflectionRad,
  flapEffectiveness,
  flapLiftSlopePerRad,
  flapMomentSlope,
  flapSource,
  liftSlopePerRad,
  servoStep,
} from "./flap.js";
import { type BodyState, STANDARD_ENVIRONMENT } from "./forces.js";
import { IDENTITY_QUAT } from "./math.js";
import { checkSimModel, RigidBodyPhysics } from "./rigid-body.js";
import { QUAD } from "./test-models.js";

const DEG = Math.PI / 180;

describe("thin-airfoil flap theory, by hand", () => {
  test("flap effectiveness τ = 1 - (θ_h - sin θ_h)/π", () => {
    // E = 0.25: cos θ_h = -0.5, θ_h = 2π/3, τ = 1 - 2/3 + (√3/2)/π = 0.608998.
    expect(flapEffectiveness(0.25)).toBeCloseTo(0.608998, 6);
    // E = 0.5: θ_h = π/2, τ = 1 - (π/2 - 1)/π = 1/2 + 1/π = 0.818310.
    expect(flapEffectiveness(0.5)).toBeCloseTo(0.81831, 5);
    // An all-moving surface turns like the whole airfoil; no flap does nothing.
    expect(flapEffectiveness(1)).toBeCloseTo(1, 12);
    expect(flapEffectiveness(0)).toBeCloseTo(0, 12);
  });

  test("pitching moment per radian -½·sin θ_h·(1 - cos θ_h)", () => {
    // E = 0.25: -½ · (√3/2) · 1.5 = -0.649519. E = 0.5: -½ · 1 · 1 = -0.5.
    expect(flapMomentSlope(0.25)).toBeCloseTo(-0.649519, 6);
    expect(flapMomentSlope(0.5)).toBeCloseTo(-0.5, 12);
    expect(flapMomentSlope(1)).toBeCloseTo(0, 12);
  });

  test("Helmbold's lift slope 2πA / (2 + √(A² + 4))", () => {
    // A = 2: 4π / (2 + 2√2) = 2.602581. A = 10: 20π / (2 + √104) = 5.150980.
    expect(liftSlopePerRad(2)).toBeCloseTo(2.602581, 6);
    expect(liftSlopePerRad(10)).toBeCloseTo(5.15098, 5);
    // Its limits: 2π for a long wing, πA/2 for a very short one.
    expect(liftSlopePerRad(1e6)).toBeCloseTo(2 * Math.PI, 4);
    expect(liftSlopePerRad(1e-4) / ((Math.PI * 1e-4) / 2)).toBeCloseTo(1, 6);
    // Panel: a·τ = 5.150980 · 0.608998 = 3.136936.
    expect(flapLiftSlopePerRad(10, 0.25)).toBeCloseTo(3.136936, 5);
  });
});

describe("servo", () => {
  const flap = { minDeflectionRad: -20 * DEG, maxDeflectionRad: 30 * DEG };

  test("commands map linearly on each side of neutral, clamped", () => {
    expect(commandedDeflectionRad(0, flap)).toBe(0);
    expect(commandedDeflectionRad(1, flap)).toBeCloseTo(30 * DEG, 12);
    expect(commandedDeflectionRad(0.5, flap)).toBeCloseTo(15 * DEG, 12);
    expect(commandedDeflectionRad(-0.5, flap)).toBeCloseTo(-10 * DEG, 12);
    expect(commandedDeflectionRad(-3, flap)).toBeCloseTo(-20 * DEG, 12);
  });

  test("runs towards the command at its rate and stops there", () => {
    // 10 rad/s over 0.01 s: at most 0.1 rad per step.
    expect(servoStep(0, 0.5, 10, 0.01)).toBeCloseTo(0.1, 12);
    expect(servoStep(0.45, 0.5, 10, 0.01)).toBeCloseTo(0.5, 12);
    expect(servoStep(0.2, -0.5, 10, 0.01)).toBeCloseTo(0.1, 12);
  });
});

/**
 * A right wing panel: hinge along +y, chord along -x, S = 0.1 m², mean chord 0.1 m, aspect ratio
 * 10, a quarter-chord flap; its force point at [-0.1, 0.5, 0] from a CG at the origin.
 */
const PANEL: FlapActuator = {
  actuatorId: "flap1",
  hingeAxisBody: [0, 1, 0],
  chordAxisBody: [-1, 0, 0],
  forcePointBody: [-0.1, 0.5, 0],
  panelAreaM2: 0.1,
  panelChordM: 0.1,
  aspectRatio: 10,
  chordFraction: 0.25,
  minDeflectionRad: -20 * DEG,
  maxDeflectionRad: 20 * DEG,
  rateRadPerS: 10,
  washed: [],
};

const flying = (velocityNed: BodyState["velocityNed"]): BodyState => ({
  positionNed: [0, 0, -10],
  velocityNed,
  attitudeNedFrd: IDENTITY_QUAT,
  angularRateFrd: [0, 0, 0],
});

describe("flap source", () => {
  test("a deflected flap at 10 m/s, by hand", () => {
    // q·S = ½ · 1.225 · 10² · 0.1 = 6.125 N. ΔF = 6.125 · 3.136936 · 0.1 = 1.921373 N along
    // ĉ × ĥ = (-x) × y = -z: up, for a trailing edge moved down (right-handed about +y).
    // ΔM = r × ΔF + q·S·c̄·(-0.649519)·δ·ĥ: r = (-0.1, 0.5, 0), ΔF = (0, 0, -1.921373):
    // Mx = 0.5 · -1.921373 = -0.960686, My = -0.1 · 1.921373 - 6.125 · 0.1 · 0.649519 · 0.1
    // = -0.192137 - 0.039783 = -0.231920.
    const source = flapSource([PANEL], [], [0, 0, 0]);
    const w = source.wrench(flying([10, 0, 0]), [], STANDARD_ENVIRONMENT, [0.1]);
    expect(w.forceNed[0]).toBeCloseTo(0, 12);
    expect(w.forceNed[1]).toBeCloseTo(0, 12);
    expect(w.forceNed[2]).toBeCloseTo(-1.921373, 5);
    expect(w.momentFrd[0]).toBeCloseTo(-0.960686, 5);
    expect(w.momentFrd[1]).toBeCloseTo(-0.23192, 5);
    expect(w.momentFrd[2]).toBeCloseTo(0, 12);
  });

  test("neutral flaps, still air or air from behind: no force", () => {
    const source = flapSource([PANEL], [], [0, 0, 0]);
    const zero = { forceNed: [0, 0, 0], momentFrd: [0, 0, 0] };
    const env = STANDARD_ENVIRONMENT;
    expect(source.wrench(flying([10, 0, 0]), [], env, [0])).toEqual(zero);
    expect(source.wrench(flying([10, 0, 0]), [], env)).toEqual(zero);
    expect(source.wrench(flying([0, 0, 0]), [], env, [0.1]).forceNed).toEqual([0, 0, 0]);
    expect(source.wrench(flying([-10, 0, 0]), [], env, [0.1]).forceNed).toEqual([0, 0, 0]);
  });

  test("only the chordwise flow counts", () => {
    // Moving sideways along the hinge adds nothing; at 10 m/s forward the force is as above.
    const source = flapSource([PANEL], [], [0, 0, 0]);
    const w = source.wrench(flying([10, 7, 0]), [], STANDARD_ENVIRONMENT, [0.1]);
    expect(w.forceNed[2]).toBeCloseTo(-1.921373, 5);
  });

  test("in a hovering propeller's slipstream, by hand", () => {
    // A rotor ahead of the panel, thrusting along +x: 5 N at command 0.5 from a 0.2 m disc.
    // vᵢ = √(T/(2ρA)) = √(5 / (2 · 1.225 · π · 0.01)) = 8.059851 m/s; the whole panel washed at
    // w/vᵢ = 1.5: V = 12.089777 m/s, q = ½ · 1.225 · V² = 89.524655 Pa.
    // ΔF = 89.524655 · 0.1 · 3.136936 · 0.1 = 2.808331 N, up.
    const rotor: Rotor = {
      actuatorId: "motor1",
      positionBody: [0.2, 0.5, 0],
      thrustAxisBody: [1, 0, 0],
      spin: 1,
      thrustCurveN: [
        [0, 0],
        [1, 10],
      ],
      torqueCurveNm: [[0, 0]],
      currentCurveA: [[0, 0]],
      propDiameterM: 0.2,
    };
    const washedPanel: FlapActuator = {
      ...PANEL,
      washed: [
        { rotor: 0, areaM2: 0.1, centroidBody: [-0.1, 0.5, 0], distanceM: 0.3, velocityRatio: 1.5 },
      ],
    };
    const source = flapSource([washedPanel], [rotor], [0, 0, 0]);
    const w = source.wrench(flying([0, 0, 0]), [0.5], STANDARD_ENVIRONMENT, [0.1]);
    expect(w.forceNed[2]).toBeCloseTo(-2.808331, 5);
    // Motor off: no slipstream, no force in still air.
    expect(source.wrench(flying([0, 0, 0]), [0], STANDARD_ENVIRONMENT, [0.1]).forceNed).toEqual([
      0, 0, 0,
    ]);
  });
});

/** The test quad with one flap on a panel behind it, no propeller over it. */
const WITH_FLAP: SimModel = { ...QUAD, flaps: [PANEL] };

describe("flaps in the rigid body", () => {
  test("the servo moves the flap at its rate and the truth reports it", () => {
    const physics = new RigidBodyPhysics(WITH_FLAP);
    expect(physics.reset({}, STANDARD_ENVIRONMENT).flapDeflectionsRad).toEqual([0]);
    // Command 1 → 20°; 10 rad/s · 0.01 s = 0.1 rad per step.
    expect(
      physics.step(0.01, { flap1: 1 }, STANDARD_ENVIRONMENT).flapDeflectionsRad?.[0],
    ).toBeCloseTo(0.1, 12);
    physics.step(0.01, { flap1: 1 }, STANDARD_ENVIRONMENT);
    // 0.3 rad after three steps; the fourth stops at 20° = 0.349 rad.
    expect(
      physics.step(0.01, { flap1: 1 }, STANDARD_ENVIRONMENT).flapDeflectionsRad?.[0],
    ).toBeCloseTo(0.3, 12);
    const t = physics.step(0.01, { flap1: 1 }, STANDARD_ENVIRONMENT);
    expect(t.flapDeflectionsRad?.[0]).toBeCloseTo(20 * DEG, 12);
    // A reset puts it back to neutral.
    expect(physics.reset({}, STANDARD_ENVIRONMENT).flapDeflectionsRad).toEqual([0]);
  });

  test("with the flaps at neutral the flight is the same as without flaps", () => {
    const a = new RigidBodyPhysics(QUAD);
    const b = new RigidBodyPhysics(WITH_FLAP);
    const start = { positionNed: [0, 0, -5] as const, velocityNed: [8, 0, 0] as const };
    a.reset(start, STANDARD_ENVIRONMENT);
    b.reset(start, STANDARD_ENVIRONMENT);
    const cmd = { motor1: 0.6, motor2: 0.6, motor3: 0.6, motor4: 0.6 };
    let ta = a.step(0.0025, cmd, STANDARD_ENVIRONMENT);
    let tb = b.step(0.0025, { ...cmd, flap1: 0 }, STANDARD_ENVIRONMENT);
    for (let i = 0; i < 400; i++) {
      ta = a.step(0.0025, cmd, STANDARD_ENVIRONMENT);
      tb = b.step(0.0025, { ...cmd, flap1: 0 }, STANDARD_ENVIRONMENT);
    }
    expect(tb.positionNed).toEqual(ta.positionNed);
    expect(tb.attitudeNedFrd).toEqual(ta.attitudeNedFrd);
  });

  test("a deflected flap in forward flight turns the aircraft", () => {
    const physics = new RigidBodyPhysics(WITH_FLAP);
    physics.reset({ positionNed: [0, 0, -5], velocityNed: [10, 0, 0] }, STANDARD_ENVIRONMENT);
    const t = physics.step(0.01, { flap1: 1 }, STANDARD_ENVIRONMENT);
    // The panel sits right of the CG and lifts: a roll to the left (negative about x).
    expect(t.angularRateFrd[0]).toBeLessThan(0);
  });

  test("a non-finite flap command is refused", () => {
    const physics = new RigidBodyPhysics(WITH_FLAP);
    physics.reset({}, STANDARD_ENVIRONMENT);
    expect(() => physics.step(0.01, { flap1: Number.NaN }, STANDARD_ENVIRONMENT)).toThrow(
      "command flap1 is not finite",
    );
  });

  test.each([
    ["flaps[0].actuatorId: used twice", { actuatorId: "motor1" }],
    ["flaps[0].hingeAxisBody: must be a unit vector", { hingeAxisBody: [0, 2, 0] }],
    ["flaps[0].chordAxisBody: must not lie along the hinge", { chordAxisBody: [0, 1, 0] }],
    ["flaps[0].panelAreaM2: must be positive and finite", { panelAreaM2: 0 }],
    ["flaps[0].rateRadPerS: must be positive and finite", { rateRadPerS: Number.NaN }],
    ["flaps[0].chordFraction: must be within 0..1", { chordFraction: 1.5 }],
    ["flaps[0].minDeflectionRad: must be within -90°..0", { minDeflectionRad: 0.1 }],
    ["flaps[0].maxDeflectionRad: must be within 0..90°", { maxDeflectionRad: 2 }],
    [
      "flaps[0].washed[0].rotor: the rotor has no propeller diameter",
      {
        washed: [
          { rotor: 0, areaM2: 0.05, centroidBody: [0, 0, 0], distanceM: 0.1, velocityRatio: 1.2 },
        ],
      },
    ],
  ] as const)("checkSimModel: %s", (message, change) => {
    const model = { ...QUAD, flaps: [{ ...PANEL, ...change } as FlapActuator] };
    expect(() => checkSimModel(model)).toThrow(message);
  });
});
