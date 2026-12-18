// The one interface every aero solver implements: geometry in, tables out. The table format itself
// lives in `design` (aero-tables.ts), since the SimModel carries it to the physics (#15).
// See docs/08-aerodynamics-and-mass.md.
import type { AeroGrid, AeroTables } from "@drone-sim/design";
import type { AeroGeometry } from "./geometry.js";

export {
  type AeroGrid,
  type AeroTables,
  COEFFICIENTS,
  type CoefficientName,
  checkTables,
} from "@drone-sim/design";

/** Geometry in, tables out. A solver can be replaced without touching the physics. */
export interface AeroSolver {
  /** Names the solver and its version; part of the input hash, so a new solver rebakes. */
  readonly id: string;
  readonly level: AeroTables["level"];
  solve(geometry: AeroGeometry, grid: AeroGrid, inputHash: string): Promise<AeroTables>;
}
