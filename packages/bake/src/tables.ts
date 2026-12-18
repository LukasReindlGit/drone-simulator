// The aero bake's output format and the one interface every aero solver implements: geometry in,
// tables out. See docs/08-aerodynamics-and-mass.md.
import type { AeroGeometry, AeroReference } from "./geometry.js";

/** The six coefficients, in this order everywhere. */
export const COEFFICIENTS = ["CL", "CD", "CY", "Cl", "Cm", "Cn"] as const;
export type CoefficientName = (typeof COEFFICIENTS)[number];

/**
 * Where the tables are sampled. Angle of attack α and sideslip β as in Stevens and Lewis, Aircraft
 * Control and Simulation, 3rd ed., eq. 2.3-6 (u = V cos α cos β, v = V sin β, w = V sin α cos β, body
 * FRD): α over the whole circle, β over -90..90 covers every direction of the air-relative velocity.
 */
export interface AeroGrid {
  alphaDeg: readonly number[];
  betaDeg: readonly number[];
  airspeedMps: readonly number[];
}

/**
 * Baked coefficient tables. Forces: lift, drag and side force in wind axes; moments: roll, pitch
 * and yaw in body axes about `reference.pointBody`, normalised by S·b, S·c and S·b. Each table is
 * indexed [airspeed][beta][alpha].
 */
export interface AeroTables {
  format: "drone-sim/aero-tables";
  version: 1;
  /** `quick` (polars + vortex lattice) or `full` (CFD), see docs/08. */
  level: "quick" | "full";
  /** Which solver made it, with its version, e.g. `xfoil6.99+avl3.52`. */
  solver: string;
  /** The hash of the inputs, as `aeroInputHash`. */
  inputHash: string;
  reference: AeroReference;
  grid: AeroGrid;
  coefficients: Record<CoefficientName, number[][][]>;
}

/** Geometry in, tables out. A solver can be replaced without touching the physics. */
export interface AeroSolver {
  /** Names the solver and its version; part of the input hash, so a new solver rebakes. */
  readonly id: string;
  readonly level: AeroTables["level"];
  solve(geometry: AeroGeometry, grid: AeroGrid, inputHash: string): Promise<AeroTables>;
}

/** Throws if the tables' shape does not match their grid or a value is not finite. */
export function checkTables(t: AeroTables): void {
  const { alphaDeg, betaDeg, airspeedMps } = t.grid;
  for (const name of COEFFICIENTS) {
    const table = t.coefficients[name];
    const bad = () => new Error(`aero tables: ${name} does not match the grid`);
    if (table?.length !== airspeedMps.length) throw bad();
    for (const plane of table) {
      if (plane.length !== betaDeg.length) throw bad();
      for (const row of plane) {
        if (row.length !== alphaDeg.length) throw bad();
        if (!row.every(Number.isFinite)) {
          throw new Error(`aero tables: ${name} has a value that is not finite`);
        }
      }
    }
  }
}
