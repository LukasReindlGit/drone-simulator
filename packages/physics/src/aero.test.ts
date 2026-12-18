import type { AeroModel, AeroTables, Rotor, SimModel } from "@drone-sim/design";
import { describe, expect, test } from "vitest";
import {
  aeroSource,
  airData,
  inducedVelocityMps,
  interpolateTables,
  shiftMoment,
  tableWrench,
  windToBody,
} from "./aero.js";
import { type BodyState, STANDARD_ENVIRONMENT } from "./forces.js";
import { IDENTITY_QUAT, quatFromAxisAngle } from "./math.js";
import { checkSimModel, RigidBodyPhysics } from "./rigid-body.js";
import { QUAD } from "./test-models.js";

const RHO = STANDARD_ENVIRONMENT.airDensityKgPerM3;

type Fn = (alphaDeg: number, betaDeg: number, airspeedMps: number) => number;

/** Tables sampled from functions of (α, β, V) on a coarse grid. */
function tablesOf(
  fns: Partial<Record<"CL" | "CD" | "CY" | "Cl" | "Cm" | "Cn", Fn>>,
  reference: Partial<AeroTables["reference"]> = {},
): AeroTables {
  const grid = {
    alphaDeg: [-180, -90, -10, 0, 10, 90, 180],
    betaDeg: [-90, -20, 0, 20, 90],
    airspeedMps: [10, 20],
  };
  const sample = (f: Fn | undefined) =>
    grid.airspeedMps.map((v) =>
      grid.betaDeg.map((b) => grid.alphaDeg.map((a) => f?.(a, b, v) ?? 0)),
    );
  return {
    format: "drone-sim/aero-tables",
    version: 1,
    level: "quick",
    solver: "test",
    inputHash: "test",
    reference: { pointBody: [0, 0, 0], areaM2: 0.1, chordM: 0.1, spanM: 0.5, ...reference },
    grid,
    coefficients: {
      CL: sample(fns.CL),
      CD: sample(fns.CD),
      CY: sample(fns.CY),
      Cl: sample(fns.Cl),
      Cm: sample(fns.Cm),
      Cn: sample(fns.Cn),
    },
  };
}

const constant =
  (c: number): Fn =>
  () =>
    c;

const atRest = (velocityNed: BodyState["velocityNed"] = [0, 0, 0]): BodyState => ({
  positionNed: [0, 0, -10],
  velocityNed,
  attitudeNedFrd: IDENTITY_QUAT,
  angularRateFrd: [0, 0, 0],
});

describe("interpolateTables", () => {
  // A function linear in each of α, β and V separately (with an α·V term) is reproduced exactly by
  // trilinear interpolation between grid points.
  const f: Fn = (a, b, v) => 0.01 * a - 0.002 * b + 0.003 * v + 0.0001 * a * v;
  const tables = tablesOf({ CL: f, Cn: (a, b) => a * b });

  test("between grid points: exact for a multilinear function", () => {
    for (const [a, b, v] of [
      [3, 7, 12],
      [-45, -50, 19],
      [170, 85, 10.5],
      [-180, -90, 20],
    ] as const) {
      expect(interpolateTables(tables, a, b, v).CL).toBeCloseTo(f(a, b, v), 12);
    }
    // α·β is bilinear in α and β: exact too, here (5·10) halfway between the four corners.
    expect(interpolateTables(tables, 5, 10, 15).Cn).toBeCloseTo(50, 12);
  });

  test("airspeed outside the grid: the nearest baked airspeed holds", () => {
    expect(interpolateTables(tables, 3, 7, 5).CL).toBeCloseTo(f(3, 7, 10), 12);
    expect(interpolateTables(tables, 3, 7, 40).CL).toBeCloseTo(f(3, 7, 20), 12);
  });
});

describe("airData", () => {
  test("airspeed, α and β of a body velocity", () => {
    // u = w = 10: V = 10√2, α = 45°, β = 0.
    const a = airData([10, 0, 10]);
    expect(a.airspeedMps).toBeCloseTo(14.142135623730951, 12);
    expect(a.alphaDeg).toBeCloseTo(45, 12);
    expect(a.betaDeg).toBe(0);
    // Straight sideways: β = 90°. Backwards: α = 180°.
    expect(airData([0, 5, 0]).betaDeg).toBeCloseTo(90, 12);
    expect(airData([-10, 0, 0]).alphaDeg).toBeCloseTo(180, 12);
    // v = V/2: β = 30°.
    expect(airData([Math.sqrt(3), 1, 0]).betaDeg).toBeCloseTo(30, 12);
  });
});

describe("windToBody", () => {
  const c = { CL: 0.8, CD: 0.1, CY: 0.05 };

  test("α = β = 0: drag back, lift up, side force right", () => {
    const f = windToBody(c, 0, 0);
    expect(f[0]).toBeCloseTo(-0.1, 15);
    expect(f[1]).toBeCloseTo(0.05, 15);
    expect(f[2]).toBeCloseTo(-0.8, 15);
  });

  test("α = 90° (moving along body +z): drag along -z, lift along +x", () => {
    const f = windToBody(c, 90, 0);
    expect(f[0]).toBeCloseTo(0.8, 15);
    expect(f[1]).toBeCloseTo(0.05, 15);
    expect(f[2]).toBeCloseTo(-0.1, 15);
  });

  test("inverse of the bake's wind-axis conversion (Stevens and Lewis 2.3)", () => {
    for (const [a, b] of [
      [17, 23],
      [-130, -60],
      [175, 5],
    ] as const) {
      const [x, y, z] = windToBody(c, a, b);
      const ca = Math.cos((a * Math.PI) / 180);
      const sa = Math.sin((a * Math.PI) / 180);
      const cb = Math.cos((b * Math.PI) / 180);
      const sb = Math.sin((b * Math.PI) / 180);
      const xs = ca * x + sa * z;
      const zs = -sa * x + ca * z;
      expect(-zs).toBeCloseTo(c.CL, 12);
      expect(-(cb * xs + sb * y)).toBeCloseTo(c.CD, 12);
      expect(-sb * xs + cb * y).toBeCloseTo(c.CY, 12);
    }
  });
});

describe("tableWrench", () => {
  test("F = q·S·C and M = q·S·(b·Cl, c·Cm, b·Cn) at 10 m/s straight ahead", () => {
    const tables = tablesOf({
      CL: constant(0.5),
      CD: constant(0.1),
      Cl: constant(0.01),
      Cm: constant(-0.02),
      Cn: constant(0.03),
    });
    // q = ½·1.225·10² = 61.25 Pa, q·S = 6.125 N.
    const w = tableWrench(tables, [10, 0, 0], RHO);
    expect(w.forceBody[0]).toBeCloseTo(-0.6125, 12);
    expect(w.forceBody[1]).toBeCloseTo(0, 12);
    expect(w.forceBody[2]).toBeCloseTo(-3.0625, 12);
    expect(w.momentRefBody[0]).toBeCloseTo(6.125 * 0.5 * 0.01, 12);
    expect(w.momentRefBody[1]).toBeCloseTo(6.125 * 0.1 * -0.02, 12);
    expect(w.momentRefBody[2]).toBeCloseTo(6.125 * 0.5 * 0.03, 12);
  });

  test("no airspeed, no force", () => {
    const w = tableWrench(tablesOf({ CD: constant(1) }), [0, 0, 0], RHO);
    expect(w.forceBody).toEqual([0, 0, 0]);
    expect(w.momentRefBody).toEqual([0, 0, 0]);
  });
});

describe("shiftMoment (moments moved to the CG)", () => {
  test("10 N of lift 5 cm ahead of the CG pitches the nose up by 0.5 N·m", () => {
    // r = ref - cg = (0.05, 0, 0); r × (0, 0, -10) = (0, 0.5, 0).
    const m = shiftMoment([0, 0, 0], [0, 0, -10], [-0.2, 0, 0], [-0.25, 0, 0]);
    expect(m[0]).toBeCloseTo(0, 15);
    expect(m[1]).toBeCloseTo(0.5, 15);
    expect(m[2]).toBeCloseTo(0, 15);
  });

  test("a moment about the reference point is kept, plus r × F", () => {
    // r = (0, 0.1, 0), F = (-2, 0, 0): r × F = (0, 0, 0.2).
    const m = shiftMoment([0.1, -0.2, 0.3], [-2, 0, 0], [0, 0.1, 0], [0, 0, 0]);
    expect(m[0]).toBeCloseTo(0.1, 15);
    expect(m[1]).toBeCloseTo(-0.2, 15);
    expect(m[2]).toBeCloseTo(0.5, 15);
  });
});

describe("inducedVelocityMps (momentum theory)", () => {
  // 4 N on a 10 cm disc: A = π·0.05² = 0.0078540 m², vₕ = √(T/(2ρA)) = √207.875 = 14.418 m/s.
  const area = Math.PI * 0.05 * 0.05;
  const vh = Math.sqrt(4 / (2 * RHO * area));

  test("hover: vᵢ = √(T/(2ρA))", () => {
    expect(vh).toBeCloseTo(14.418, 3);
    expect(inducedVelocityMps(4, area, RHO, 0, 0)).toBeCloseTo(vh, 9);
  });

  test("axial climb at 5 m/s: vᵢ = -V/2 + √((V/2)² + vₕ²)", () => {
    expect(inducedVelocityMps(4, area, RHO, 5, 0)).toBeCloseTo(-2.5 + Math.sqrt(6.25 + vh * vh), 9);
  });

  test("edgewise flight at 20 m/s: vᵢ·√(V² + vᵢ²) = vₕ²", () => {
    const v = inducedVelocityMps(4, area, RHO, 0, 20);
    expect(v * Math.sqrt(400 + v * v)).toBeCloseTo(vh * vh, 8);
    expect(v).toBeLessThan(vh);
  });

  test("no thrust, no wash", () => {
    expect(inducedVelocityMps(0, area, RHO, 3, 4)).toBe(0);
  });
});

/** One rotor at the origin pulling along +x with a 10 cm propeller and a constant 4 N. */
const ROTOR: Rotor = {
  actuatorId: "motor1",
  positionBody: [0, 0, 0],
  thrustAxisBody: [1, 0, 0],
  spin: 1,
  thrustCurveN: [
    [0, 4],
    [1, 4],
  ],
  torqueCurveNm: [
    [0, 0],
    [1, 0],
  ],
  currentCurveA: [
    [0, 0],
    [1, 0],
  ],
  propDiameterM: 0.1,
};

describe("aeroSource", () => {
  test("whole aircraft: the tables' moment moved from the reference point to the CG", () => {
    // Lift only, CL = 1, at 10 m/s: F = (0, 0, -6.125) N. Reference 5 cm ahead of the CG:
    // M = (0.05, 0, 0) × (0, 0, -6.125) = (0, 0.30625, 0).
    const aero: AeroModel = {
      tables: tablesOf({ CL: constant(1) }, { pointBody: [-0.2, 0, 0] }),
      panelAreaM2: 0.1,
      washed: [],
    };
    const w = aeroSource(aero, [], [-0.25, 0, 0]).wrench(
      atRest([10, 0, 0]),
      [],
      STANDARD_ENVIRONMENT,
    );
    expect(w.forceNed[2]).toBeCloseTo(-6.125, 12);
    expect(w.momentFrd[1]).toBeCloseTo(0.30625, 12);
  });

  test("the force is turned into NED by the attitude", () => {
    // Nose up 90° (a hovering tailsitter) climbing at 10 m/s: body velocity (10, 0, 0), drag
    // CD = 1 along body -x, which is NED down.
    const aero: AeroModel = { tables: tablesOf({ CD: constant(1) }), panelAreaM2: 0.1, washed: [] };
    const state = {
      ...atRest([0, 0, -10]),
      attitudeNedFrd: quatFromAxisAngle([0, 1, 0], Math.PI / 2),
    };
    const w = aeroSource(aero, [], [0, 0, 0]).wrench(state, [], STANDARD_ENVIRONMENT);
    expect(w.forceNed[0]).toBeCloseTo(0, 9);
    expect(w.forceNed[1]).toBeCloseTo(0, 9);
    expect(w.forceNed[2]).toBeCloseTo(6.125, 9);
  });

  test("prop wash at rest: the washed area's share of the drag at the slipstream's speed", () => {
    // vᵢ = 14.418 m/s (above), w = 1.6·vᵢ = 23.069 m/s at the washed area; q = ½ρw² = 325.95 Pa.
    // CD = 0.1, S = 0.1: q·S·CD = 3.2595 N for the whole aircraft; the washed 0.01 m² of 0.2 m² of
    // panels get 5 % of it, 0.162975 N, against the wash: along body -x. It acts at (-0.04, 0.03, 0),
    // 0.1 m behind a CG at (0.06, 0, 0): M = (-0.1, 0.03, 0) × (-0.162975, 0, 0) = (0, 0, 0.0048892).
    const aero: AeroModel = {
      tables: tablesOf({ CD: constant(0.1) }),
      panelAreaM2: 0.2,
      washed: [
        {
          rotor: 0,
          areaM2: 0.01,
          centroidBody: [-0.04, 0.03, 0],
          distanceM: 0.04,
          velocityRatio: 1.6,
        },
      ],
    };
    const vi = Math.sqrt(4 / (2 * RHO * Math.PI * 0.0025));
    const drag = 0.05 * 0.5 * RHO * (1.6 * vi) ** 2 * 0.1 * 0.1;
    expect(drag).toBeCloseTo(0.162975, 5);
    const w = aeroSource(aero, [ROTOR], [0.06, 0, 0]).wrench(atRest(), [1], STANDARD_ENVIRONMENT);
    expect(w.forceNed[0]).toBeCloseTo(-drag, 12);
    expect(w.forceNed[1]).toBeCloseTo(0, 12);
    expect(w.forceNed[2]).toBeCloseTo(0, 12);
    expect(w.momentFrd[0]).toBeCloseTo(0, 12);
    expect(w.momentFrd[1]).toBeCloseTo(0, 12);
    expect(w.momentFrd[2]).toBeCloseTo(0.03 * drag, 12);
  });

  test("prop wash replaces, not adds to, the free stream on the washed area", () => {
    // Flying at 15 m/s along the thrust axis with the motor off (thrust curve 0): no wash, so the
    // source gives exactly the whole aircraft's free-stream force.
    const off: Rotor = {
      ...ROTOR,
      thrustCurveN: [
        [0, 0],
        [1, 0],
      ],
    };
    const aero: AeroModel = {
      tables: tablesOf({ CD: constant(0.1) }),
      panelAreaM2: 0.2,
      washed: [
        { rotor: 0, areaM2: 0.01, centroidBody: [0, 0, 0], distanceM: 0.04, velocityRatio: 1.6 },
      ],
    };
    const v: BodyState["velocityNed"] = [15, 0, 0];
    const w = aeroSource(aero, [off], [0, 0, 0]).wrench(atRest(v), [1], STANDARD_ENVIRONMENT);
    expect(w.forceNed[0]).toBeCloseTo(-0.5 * RHO * 225 * 0.1 * 0.1, 12);
    // With the motor on, the washed 5 % see (15 + w) m/s instead of 15 m/s: more drag.
    const on = aeroSource(aero, [ROTOR], [0, 0, 0]).wrench(atRest(v), [1], STANDARD_ENVIRONMENT);
    const vi = inducedVelocityMps(4, Math.PI * 0.0025, RHO, 15, 0);
    const local = 15 + 1.6 * vi;
    const expected = -0.5 * RHO * 0.1 * 0.1 * (225 + 0.05 * (local * local - 225));
    expect(on.forceNed[0]).toBeCloseTo(expected, 12);
  });

  test("RigidBodyPhysics flies a model with aero: drag slows a body in free flight", () => {
    const model: SimModel = {
      ...QUAD,
      aero: { tables: tablesOf({ CD: constant(1) }), panelAreaM2: 0.1, washed: [] },
    };
    const physics = new RigidBodyPhysics(model);
    const env = { ...STANDARD_ENVIRONMENT, gravityMps2: 0 };
    physics.reset({ positionNed: [0, 0, -100], velocityNed: [20, 0, 0] }, env);
    const s = physics.step(0.001, {}, env);
    // a = -q·S·CD/m = -(½·1.225·400·0.1)/m at the start of the step.
    expect(s.accelerationNed[0]).toBeLessThan(0);
    expect(s.velocityNed[0]).toBeCloseTo(20 - (0.5 * RHO * 400 * 0.1 * 0.001) / QUAD.massKg, 4);
  });
});

describe("checkSimModel with aero", () => {
  const good: AeroModel = { tables: tablesOf({}), panelAreaM2: 0.1, washed: [] };

  test("accepts a complete aero model", () => {
    expect(() => checkSimModel({ ...QUAD, aero: good })).not.toThrow();
  });

  test("rejects tables that do not cover every direction or do not match their grid", () => {
    const t = good.tables;
    const partial = { ...t, grid: { ...t.grid, alphaDeg: [-90, -10, 0, 10, 90, 120, 170] } };
    expect(() => checkSimModel({ ...QUAD, aero: { ...good, tables: partial } })).toThrow(
      /alphaDeg/,
    );
    const short = { ...t, coefficients: { ...t.coefficients, Cm: [] } };
    expect(() => checkSimModel({ ...QUAD, aero: { ...good, tables: short } })).toThrow(/Cm/);
  });

  test("rejects a washed area of a rotor that is not there or has no propeller", () => {
    const washed = [
      { rotor: 9, areaM2: 0.01, centroidBody: [0, 0, 0] as const, distanceM: 0, velocityRatio: 1 },
    ];
    expect(() => checkSimModel({ ...QUAD, aero: { ...good, washed } })).toThrow(
      /washed\[0\]\.rotor/,
    );
    const own = [{ ...washed[0], rotor: 0 }] as AeroModel["washed"];
    expect(() => checkSimModel({ ...QUAD, aero: { ...good, washed: own } })).toThrow(/propeller/);
  });
});
