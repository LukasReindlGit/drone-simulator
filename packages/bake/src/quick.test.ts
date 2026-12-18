// The quick solver with stand-ins for XFOIL and AVL: the wiring, the slope and interference ratios
// and the symmetry of the tables. quick-solvers.test.ts runs the real programs.
import { readFileSync } from "node:fs";
import { loadAircraft } from "@drone-sim/design";
import { describe, expect, test } from "vitest";
import type { AvlCase, AvlSurfaceForce } from "./avl.js";
import { type AeroGeometry, aeroGeometry } from "./geometry.js";
import type { PolarPoint } from "./poststall.js";
import { type QuickBakeReport, QuickSolver, roundReynolds } from "./quick.js";
import { panelForce, THIN_AIRFOIL, velocityDirection } from "./strips.js";
import { type AeroGrid, checkTables } from "./tables.js";

const DEG = Math.PI / 180;
const example = aeroGeometry(
  loadAircraft(
    readFileSync(
      new URL("../../../examples/x-tail-tailsitter/aircraft.yaml", import.meta.url),
      "utf8",
    ),
  ).skeleton,
);

/** A linear polar, c_l = 5.5·α, c_d = 0.02 + α², stall at ±12°, every 1°. */
async function polar(): Promise<PolarPoint[]> {
  return Array.from({ length: 25 }, (_, i) => {
    const a = (i - 12) * DEG;
    return { alphaRad: a, cl: 5.5 * a, cd: 0.02 + a * a };
  });
}

/**
 * Stand-in AVL: each panel's force is the thin-airfoil strip force times 0.6 (its X alone) and,
 * flown with the other X, the tail's times another 0.4. Returned as AVL writes it: CL and CD in
 * stability axes (CL = X sin α - Z cos α, CD = -X cos α - Z sin α), CY body y.
 */
async function surfaces(
  g: AeroGeometry,
  cases: readonly AvlCase[],
): Promise<Map<string, AvlSurfaceForce>[]> {
  const whole = new Set(g.panels.map((p) => p.component)).size > 1;
  return cases.map((c) => {
    const a = c.alphaDeg * DEG;
    const v = velocityDirection(a, c.betaDeg * DEG);
    const out = new Map<string, AvlSurfaceForce>();
    for (const p of g.panels) {
      const k = 0.6 * (whole && p.component === "tail" ? 0.4 : 1);
      const [x, y, z] = panelForce(p, THIN_AIRFOIL, v, g.reference).force.map((f) => f * k) as [
        number,
        number,
        number,
      ];
      out.set(p.id, {
        CL: x * Math.sin(a) - z * Math.cos(a),
        CD: -x * Math.cos(a) - z * Math.sin(a),
        CY: y,
      });
    }
    return out;
  });
}

const grid: AeroGrid = {
  alphaDeg: [-180, -90, -30, -10, -4, 0, 4, 10, 30, 90, 180],
  betaDeg: [-20, 0, 20],
  airspeedMps: [8, 16],
};

describe("QuickSolver with stand-in programs", async () => {
  const asked: number[] = [];
  const solver = new QuickSolver({
    polar: (_a, re) => {
      asked.push(re);
      return polar();
    },
    surfaces,
  });
  const t = await solver.solve(example, grid, "h");
  const report: QuickBakeReport = solver.report;
  const at = (name: keyof typeof t.coefficients, v: number, b: number, a: number) =>
    t.coefficients[name][grid.airspeedMps.indexOf(v)]?.[grid.betaDeg.indexOf(b)]?.[
      grid.alphaDeg.indexOf(a)
    ] as number;

  test("slope ratio from each X alone, interference from the whole aircraft", () => {
    for (const id of ["wing_1", "wing_4", "tail_1", "tail_3"]) {
      expect(report.slopeRatio[id]).toBeCloseTo(0.6, 9);
    }
    expect(report.interference.wing_2).toBeCloseTo(1, 9);
    expect(report.interference.tail_2).toBeCloseTo(0.4, 9);
  });

  test("one XFOIL run per chord and airspeed, Reynolds number from the MAC", () => {
    // Main MAC 0.097195 m, tail chord 0.06 m: Re = V·c/ν, two digits.
    expect([...new Set(asked)].sort((a, b) => a - b)).toEqual(
      [8 * 0.06, 8 * 0.097195, 16 * 0.06, 16 * 0.097195]
        .map((x) => roundReynolds(x / 1.46073e-5))
        .sort((a, b) => a - b),
    );
  });

  test("a cambered airfoil is refused (left and right panels' normals point opposite ways)", async () => {
    const cambered = {
      ...example,
      panels: example.panels.map((p) => ({ ...p, airfoil: "NACA 2412" })),
    };
    await expect(new QuickSolver({ polar, surfaces }).solve(cambered, grid, "h")).rejects.toThrow(
      /only symmetric airfoils/,
    );
  });

  test("tables: shape, header, finite", () => {
    expect(() => checkTables(t)).not.toThrow();
    expect(t.solver).toBe(solver.id);
    expect(t.inputHash).toBe("h");
    expect(t.reference).toEqual(example.reference);
  });

  test("symmetric X: C_L, C_m odd in α and C_D even at β = 0; mirror in β", () => {
    for (const v of grid.airspeedMps) {
      for (const a of [4, 10, 30, 90]) {
        expect(at("CL", v, 0, a)).toBeCloseTo(-at("CL", v, 0, -a), 9);
        expect(at("Cm", v, 0, a)).toBeCloseTo(-at("Cm", v, 0, -a), 9);
        expect(at("CD", v, 0, a)).toBeCloseTo(at("CD", v, 0, -a), 9);
      }
      for (const a of grid.alphaDeg) {
        expect(at("CL", v, 20, a)).toBeCloseTo(at("CL", v, -20, a), 9);
        expect(at("CY", v, 20, a)).toBeCloseTo(-at("CY", v, -20, a), 9);
        expect(at("Cn", v, 20, a)).toBeCloseTo(-at("Cn", v, -20, a), 9);
        expect(at("Cl", v, 20, a)).toBeCloseTo(-at("Cl", v, -20, a), 9);
      }
    }
  });

  test("lift slope positive, drag positive", () => {
    for (const v of grid.airspeedMps) {
      expect(at("CL", v, 0, 4)).toBeGreaterThan(0);
      for (const b of grid.betaDeg) {
        for (const a of grid.alphaDeg) expect(at("CD", v, b, a)).toBeGreaterThan(0);
      }
    }
  });
});
