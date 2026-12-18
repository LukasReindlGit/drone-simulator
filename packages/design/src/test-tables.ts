// Small aero tables for the unit tests (not exported from the package): coefficients sampled from
// functions on a coarse grid, the same at every sideslip.
import type { AeroTables } from "./aero-tables.js";

export type TableFn = (alphaDeg: number, airspeedMps: number) => number;

/** Tables with lift `cl`, pitching moment `cm` and drag `cd` (0.05 by default), the rest zero. */
export function tablesOf(
  cl: TableFn,
  cm: TableFn,
  reference: Partial<AeroTables["reference"]> = {},
  cd: TableFn = () => 0.05,
): AeroTables {
  const grid = {
    alphaDeg: [-90, -4, -2, 0, 2, 4, 10, 20, 90],
    betaDeg: [-20, 0, 20],
    airspeedMps: [10, 20],
  };
  const sample = (f: TableFn) =>
    grid.airspeedMps.map((v) => grid.betaDeg.map(() => grid.alphaDeg.map((a) => f(a, v))));
  const zero = sample(() => 0);
  return {
    format: "drone-sim/aero-tables",
    version: 1,
    level: "quick",
    solver: "test",
    inputHash: "test",
    reference: { pointBody: [-0.2, 0, 0], areaM2: 0.1, chordM: 0.1, spanM: 0.5, ...reference },
    grid,
    coefficients: { CL: sample(cl), CD: sample(cd), CY: zero, Cl: zero, Cm: sample(cm), Cn: zero },
  };
}

/**
 * Lift 0.08 per degree from -10 to 10° (plus `extra(V)` at 10°), 0.6 at ±20°, 0 at ±90°: C_L,max
 * 0.8 (+ extra) at 10°.
 */
export const linearLift =
  (extra: (airspeedMps: number) => number = () => 0): TableFn =>
  (a, v) => {
    const s = Math.sign(a);
    const m = Math.abs(a);
    if (m <= 10) return 0.08 * a + (m === 10 ? s * extra(v) : 0);
    if (m <= 20) return s * 0.6;
    return (s * 0.6 * (90 - m)) / 70;
  };
