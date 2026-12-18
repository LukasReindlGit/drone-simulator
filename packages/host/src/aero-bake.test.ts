import { mkdirSync, mkdtempSync, rmSync, utimesSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import {
  type AeroGrid,
  type AeroTables,
  aeroGeometry,
  aeroInputHash,
  aeroTablesPath,
  QuickSolver,
} from "@drone-sim/bake";
import type { Skeleton } from "@drone-sim/design";
import { afterEach, describe, expect, test } from "vitest";
import { aeroInfo, findAeroBake } from "./aero-bake.js";
import { loadExampleAircraft } from "./example-aircraft.js";

const SKELETON = loadExampleAircraft().skeleton;
const QUICK = new QuickSolver().id;
const GRID: AeroGrid = { alphaDeg: [-180, 0, 180], betaDeg: [-90, 0, 90], airspeedMps: [10] };

function tables(skeleton: Skeleton, solver: string, level: AeroTables["level"]): AeroTables {
  const geometry = aeroGeometry(skeleton);
  const zeros = () => [GRID.betaDeg.map(() => GRID.alphaDeg.map(() => 0))];
  return {
    format: "drone-sim/aero-tables",
    version: 1,
    level,
    solver,
    inputHash: aeroInputHash(geometry, GRID, solver),
    reference: geometry.reference,
    grid: GRID,
    coefficients: { CL: zeros(), CD: zeros(), CY: zeros(), Cl: zeros(), Cm: zeros(), Cn: zeros() },
  };
}

/** The example with a longer tail: a different geometry, so a different hash. */
const OTHER: Skeleton = {
  ...SKELETON,
  wings: SKELETON.wings.map((w) => ({
    ...w,
    tipLeadingEdge: [w.tipLeadingEdge[0], w.tipLeadingEdge[1] * 1.1, w.tipLeadingEdge[2] * 1.1],
  })),
};

let dir: string | undefined;
afterEach(() => {
  if (dir !== undefined) rmSync(dir, { recursive: true, force: true });
  dir = undefined;
});

/** A fresh aircraft directory with these files in baked/, modified at t seconds (in order). */
function aircraftDir(files: AeroTables[], junk: Record<string, string> = {}): string {
  dir = mkdtempSync(join(tmpdir(), "drone-sim-aero-"));
  mkdirSync(join(dir, "baked"));
  files.forEach((t, i) => {
    const path = aeroTablesPath(dir as string, t.inputHash);
    writeFileSync(path, JSON.stringify(t));
    utimesSync(path, 1000 + i, 1000 + i);
  });
  for (const [name, text] of Object.entries(junk)) writeFileSync(join(dir, "baked", name), text);
  return dir;
}

describe("findAeroBake", () => {
  test("no baked/ directory, or nothing usable in it: none", () => {
    dir = mkdtempSync(join(tmpdir(), "drone-sim-aero-"));
    expect(findAeroBake(dir, SKELETON)).toEqual({ status: "none" });
    rmSync(dir, { recursive: true });
    const junk = aircraftDir([], { "aero-0123.json": "{nope", "notes.txt": "x" });
    expect(findAeroBake(junk, SKELETON)).toEqual({ status: "none" });
  });

  test("a quick bake of this skeleton by the current method is current", () => {
    const current = tables(SKELETON, QUICK, "quick");
    const bake = findAeroBake(aircraftDir([current]), SKELETON);
    expect(bake.status).toBe("current");
    expect(bake.status !== "none" && bake.tables.inputHash).toBe(current.inputHash);
    expect(aeroInfo(bake)).toEqual({ level: "quick", stale: false, solver: QUICK });
  });

  test("another geometry or an older quick method is stale, and the current bake wins over both", () => {
    const otherGeometry = tables(OTHER, QUICK, "quick");
    const olderMethod = tables(SKELETON, "quick:xfoil6.99+avl3.52:strips-1", "quick");
    // Only stale ones: the newest of them is flown.
    const stale = findAeroBake(aircraftDir([otherGeometry, olderMethod]), SKELETON);
    expect(stale.status).toBe("stale");
    expect(stale.status !== "none" && stale.tables.solver).toBe(olderMethod.solver);
    expect(aeroInfo(stale)).toMatchObject({ level: "quick", stale: true });
    rmSync(dir as string, { recursive: true });
    // With a current one among them (written first, so the oldest): it wins.
    const current = tables(SKELETON, QUICK, "quick");
    const mixed = findAeroBake(aircraftDir([current, otherGeometry, olderMethod]), SKELETON);
    expect(mixed.status).toBe("current");
    expect(mixed.status !== "none" && mixed.tables.inputHash).toBe(current.inputHash);
  });

  test("a current full bake wins over a current quick one", () => {
    const full = tables(SKELETON, "full:openfoam-test", "full");
    const quick = tables(SKELETON, QUICK, "quick");
    const bake = findAeroBake(aircraftDir([full, quick]), SKELETON);
    expect(bake.status).toBe("current");
    expect(aeroInfo(bake)).toEqual({ level: "full", stale: false, solver: "full:openfoam-test" });
  });

  test("tables that do not match their grid are skipped", () => {
    const broken = { ...tables(SKELETON, QUICK, "quick"), grid: { ...GRID, airspeedMps: [5, 10] } };
    expect(findAeroBake(aircraftDir([broken]), SKELETON)).toEqual({ status: "none" });
  });

  test("tables that do not cover every flow direction are skipped, not flown", () => {
    const geometry = aeroGeometry(SKELETON);
    const grid: AeroGrid = { alphaDeg: [-30, 0, 30], betaDeg: [-90, 0, 90], airspeedMps: [10] };
    const partial = { ...tables(SKELETON, QUICK, "quick"), grid };
    partial.inputHash = aeroInputHash(geometry, grid, QUICK);
    expect(findAeroBake(aircraftDir([partial]), SKELETON)).toEqual({ status: "none" });
  });

  test("no bake: the browser is told so", () => {
    expect(aeroInfo({ status: "none" })).toEqual({ level: "none", stale: false });
  });
});
