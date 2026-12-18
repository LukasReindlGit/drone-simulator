// The quick bake of the example aircraft with the real XFOIL and AVL. Needs docker/aero:
// scripts/aero-bake.sh sets DRONE_SIM_AERO=1 and runs this file in that image (CI job aero-bake).
import { mkdtemp, readFile, rm } from "node:fs/promises";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { loadAircraft } from "@drone-sim/design";
import { afterAll, beforeAll, describe, expect, test } from "vitest";
import { bakeAero } from "./cache.js";
import { type AeroGeometry, aeroGeometry } from "./geometry.js";
import { QUICK_GRID, QuickSolver } from "./quick.js";
import { type AeroGrid, type AeroTables, checkTables } from "./tables.js";

const enabled = process.env.DRONE_SIM_AERO === "1";

describe.skipIf(!enabled)("quick bake of the x-tail example with XFOIL and AVL", () => {
  let geometry: AeroGeometry;
  let dir: string;
  let solver: QuickSolver;
  let first: Awaited<ReturnType<typeof bakeAero>>;
  let t: AeroTables;
  let g: AeroGrid;
  beforeAll(async () => {
    const text = await readFile(
      new URL("../../../examples/x-tail-tailsitter/aircraft.yaml", import.meta.url),
      "utf8",
    );
    geometry = aeroGeometry(loadAircraft(text).skeleton);
    dir = await mkdtemp(join(tmpdir(), "drone-sim-bake-"));
    solver = new QuickSolver();
    first = await bakeAero(dir, geometry, QUICK_GRID, solver);
    t = first.tables;
    g = t.grid;
  }, 300_000);
  afterAll(() => rm(dir, { recursive: true, force: true }));
  const at = (name: keyof AeroTables["coefficients"], v: number, b: number, a: number) =>
    t.coefficients[name][g.airspeedMps.indexOf(v)]?.[g.betaDeg.indexOf(b)]?.[
      g.alphaDeg.indexOf(a)
    ] as number;

  test("baked into baked/ and read back by its input hash the second time", async () => {
    expect(first.cached).toBe(false);
    expect(first.path.startsWith(join(dir, "baked", "aero-"))).toBe(true);
    const again = await bakeAero(dir, geometry, QUICK_GRID, new QuickSolver());
    expect(again.cached).toBe(true);
    // As JSON text: the file holds 0 where the fresh tables may hold -0.
    expect(JSON.stringify(again.tables)).toBe(JSON.stringify(t));
    expect(() => checkTables(t)).not.toThrow();
  });

  test("AVL: every panel has a slope ratio in (0, 1); the main X's downwash cuts the tail's", () => {
    for (const k of Object.values(solver.report.slopeRatio)) {
      expect(k).toBeGreaterThan(0);
      expect(k).toBeLessThan(1);
    }
    for (const [id, f] of Object.entries(solver.report.interference)) {
      if (id.startsWith("wing_")) expect(f).toBeCloseTo(1, 1);
      else expect(f).toBeLessThan(1);
    }
  });

  // AVL prints its surface forces with four decimals, so the slope ratios of mirrored panels may
  // differ in the fourth digit: symmetric to that precision. (The section polar is mirrored exactly,
  // see mirrorPositiveHalf; before that, XFOIL's two sweeps made Cl at β = ±5° the same sign.)
  const mirrored = (x: number, y: number) =>
    expect(Math.abs(x - y)).toBeLessThanOrEqual(1e-3 * (1 + Math.abs(x)));

  test("symmetry: the X is the same mirrored in y and in z", () => {
    for (const v of g.airspeedMps) {
      for (const b of g.betaDeg.filter((x) => x > 0)) {
        for (const a of g.alphaDeg) {
          mirrored(at("CL", v, b, a), at("CL", v, -b, a));
          mirrored(at("CD", v, b, a), at("CD", v, -b, a));
          mirrored(at("Cm", v, b, a), at("Cm", v, -b, a));
          mirrored(at("CY", v, b, a), -at("CY", v, -b, a));
          mirrored(at("Cl", v, b, a), -at("Cl", v, -b, a));
          mirrored(at("Cn", v, b, a), -at("Cn", v, -b, a));
        }
      }
      for (const a of g.alphaDeg.filter((x) => x > 0)) {
        mirrored(at("CL", v, 0, a), -at("CL", v, 0, -a));
        mirrored(at("CD", v, 0, a), at("CD", v, 0, -a));
        mirrored(at("Cm", v, 0, a), -at("Cm", v, 0, -a));
      }
    }
  });

  test("lift slope positive through zero at every airspeed", () => {
    for (const v of g.airspeedMps) {
      mirrored(at("CL", v, 0, 0), 0);
      expect(at("CL", v, 0, 2)).toBeGreaterThan(0);
      expect(at("CL", v, 0, 10)).toBeGreaterThan(at("CL", v, 0, 2));
    }
  });

  test("drag positive everywhere, largest broadside", () => {
    for (const plane of t.coefficients.CD) {
      for (const row of plane) for (const cd of row) expect(cd).toBeGreaterThan(0);
    }
    for (const v of g.airspeedMps) {
      expect(at("CD", v, 0, 90)).toBeGreaterThan(10 * at("CD", v, 0, 0));
    }
  });
});
