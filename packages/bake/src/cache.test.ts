import { mkdtemp, readdir, readFile, rm } from "node:fs/promises";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { afterEach, describe, expect, test } from "vitest";
import { aeroInputHash, aeroTablesPath, bakeAero, canonicalJson } from "./cache.js";
import { type AeroGeometry, PLACEHOLDER_AIRFOIL } from "./geometry.js";
import { type AeroGrid, type AeroSolver, type AeroTables, COEFFICIENTS } from "./tables.js";

const geometry: AeroGeometry = {
  panels: [
    {
      id: "wing_1",
      component: "main",
      rootLeadingEdge: [0, 0, 0],
      rootChordM: 0.1,
      tipLeadingEdge: [0, 0.3, 0],
      tipChordM: 0.1,
      airfoil: PLACEHOLDER_AIRFOIL,
    },
  ],
  reference: { pointBody: [-0.025, 0, 0], areaM2: 0.03, chordM: 0.1, spanM: 0.6 },
};
const grid: AeroGrid = { alphaDeg: [-10, 0, 10], betaDeg: [0], airspeedMps: [10] };

/** A stand-in solver: constant tables, counting its calls. */
class FakeSolver implements AeroSolver {
  readonly level = "quick";
  calls = 0;
  constructor(readonly id = "fake-1") {}
  async solve(g: AeroGeometry, gr: AeroGrid, inputHash: string): Promise<AeroTables> {
    this.calls++;
    const table = gr.airspeedMps.map(() => gr.betaDeg.map(() => gr.alphaDeg.map(() => 0.1)));
    return {
      format: "drone-sim/aero-tables",
      version: 1,
      level: "quick",
      solver: this.id,
      inputHash,
      reference: g.reference,
      grid: gr,
      coefficients: Object.fromEntries(
        COEFFICIENTS.map((c) => [c, structuredClone(table)]),
      ) as AeroTables["coefficients"],
    };
  }
}

const dirs: string[] = [];
afterEach(async () => {
  await Promise.all(dirs.splice(0).map((d) => rm(d, { recursive: true, force: true })));
});
async function tempDir() {
  const d = await mkdtemp(join(tmpdir(), "drone-sim-bake-"));
  dirs.push(d);
  return d;
}

describe("input hash", () => {
  test("canonical JSON ignores key order", () => {
    expect(canonicalJson({ b: 1, a: { d: [2, { y: 1, x: 0 }], c: 3 } })).toBe(
      '{"a":{"c":3,"d":[2,{"x":0,"y":1}]},"b":1}',
    );
  });

  test("changes with the geometry, the grid and the solver, not with key order", () => {
    const h = aeroInputHash(geometry, grid, "fake-1");
    expect(h).toMatch(/^[0-9a-f]{64}$/);
    const reordered = { reference: geometry.reference, panels: geometry.panels };
    expect(aeroInputHash(reordered, grid, "fake-1")).toBe(h);
    const longer = {
      ...geometry,
      panels: [{ ...(geometry.panels[0] as AeroGeometry["panels"][0]), tipChordM: 0.09 }],
    };
    expect(aeroInputHash(longer, grid, "fake-1")).not.toBe(h);
    expect(aeroInputHash(geometry, { ...grid, airspeedMps: [12] }, "fake-1")).not.toBe(h);
    expect(aeroInputHash(geometry, grid, "fake-2")).not.toBe(h);
  });
});

describe("bakeAero", () => {
  test("solves once, then reads baked/ for the same inputs", async () => {
    const dir = await tempDir();
    const solver = new FakeSolver();
    const first = await bakeAero(dir, geometry, grid, solver);
    expect(first.cached).toBe(false);
    expect(first.path).toBe(aeroTablesPath(dir, aeroInputHash(geometry, grid, solver.id)));
    expect(JSON.parse(await readFile(first.path, "utf8"))).toEqual(first.tables);
    const second = await bakeAero(dir, geometry, grid, solver);
    expect(second.cached).toBe(true);
    expect(second.tables).toEqual(first.tables);
    expect(solver.calls).toBe(1);
    expect(await readdir(join(dir, "baked"))).toEqual([first.path.split("/").pop()]);
  });

  test("another input is another file; the old one stays", async () => {
    const dir = await tempDir();
    const solver = new FakeSolver();
    await bakeAero(dir, geometry, grid, solver);
    await bakeAero(dir, geometry, { ...grid, airspeedMps: [5] }, solver);
    expect(solver.calls).toBe(2);
    expect(await readdir(join(dir, "baked"))).toHaveLength(2);
  });

  test("refuses tables that do not match their grid", async () => {
    const dir = await tempDir();
    const solver = new FakeSolver();
    solver.solve = async (g, gr, h) => {
      const t = await FakeSolver.prototype.solve.call(solver, g, gr, h);
      t.coefficients.CD[0]?.[0]?.pop();
      return t;
    };
    await expect(bakeAero(dir, geometry, grid, solver)).rejects.toThrow(/CD does not match/);
  });
});
