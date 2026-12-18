// Which aero bake an aircraft flies with (#15): the tables in its `baked/` directory, checked against
// the aircraft's current skeleton by their input hash (docs/08-aerodynamics-and-mass.md, "When a bake
// becomes stale"). The host does the file I/O; design compiles the tables into the SimModel.
import { readdirSync, readFileSync, statSync } from "node:fs";
import { join } from "node:path";
import {
  type AeroTables,
  aeroGeometry,
  aeroInputHash,
  checkTables,
  QuickSolver,
} from "@drone-sim/bake";
import type { Skeleton } from "@drone-sim/design";
import type { AeroInfo } from "@drone-sim/protocol";

/**
 * The bake an aircraft flies with:
 * - `current`: baked from this skeleton, by the current quick method or by a full bake;
 * - `stale`: baked from another skeleton or by an older quick method. It is still flown (the
 *   nearest thing there is), and the browser says it is stale;
 * - `none`: no tables at all: the aircraft flies without aerodynamics.
 */
export type AeroBake =
  | { status: "current" | "stale"; tables: AeroTables; path: string }
  | { status: "none" };

/** The quick method's id today: quick bakes by any other id are stale (the method changed). */
const CURRENT_QUICK_SOLVER = new QuickSolver().id;

/**
 * Looks through `<aircraftDir>/baked/aero-*.json`. A file is current when its input hash is the hash
 * of this skeleton's aero geometry with the file's own grid and solver, and that solver is the
 * current quick method or a full bake. A current full bake wins over a current quick one; with no
 * current bake the newest stale file (by modification time) is used. Files that are not aero tables
 * or do not match their grid are skipped.
 */
export function findAeroBake(aircraftDir: string, skeleton: Skeleton): AeroBake {
  const dir = join(aircraftDir, "baked");
  let names: string[];
  try {
    names = readdirSync(dir);
  } catch (e) {
    if ((e as NodeJS.ErrnoException).code === "ENOENT") return { status: "none" };
    throw e;
  }
  const geometry = aeroGeometry(skeleton);
  const found: { tables: AeroTables; path: string; current: boolean; mtimeMs: number }[] = [];
  for (const name of names.filter((n) => /^aero-[0-9a-f]+\.json$/.test(n)).sort()) {
    const path = join(dir, name);
    let tables: AeroTables;
    try {
      tables = JSON.parse(readFileSync(path, "utf8")) as AeroTables;
      if (tables.format !== "drone-sim/aero-tables" || tables.version !== 1) continue;
      checkTables(tables);
      if (!coversEveryDirection(tables)) continue;
    } catch {
      continue;
    }
    const sameGeometry = tables.inputHash === aeroInputHash(geometry, tables.grid, tables.solver);
    const method = tables.level === "full" || tables.solver === CURRENT_QUICK_SOLVER;
    found.push({ tables, path, current: sameGeometry && method, mtimeMs: statSync(path).mtimeMs });
  }
  const rank = (f: (typeof found)[number]) => (f.current ? (f.tables.level === "full" ? 2 : 1) : 0);
  const best = found.sort((a, b) => rank(b) - rank(a) || b.mtimeMs - a.mtimeMs)[0];
  if (best === undefined) return { status: "none" };
  return { status: best.current ? "current" : "stale", tables: best.tables, path: best.path };
}

/**
 * What the physics needs to fly the tables (checkSimModel): α from -180 to 180°, β from -90 to 90°
 * and positive airspeeds. Tables on another grid are skipped instead of failing the flight.
 */
function coversEveryDirection(t: AeroTables): boolean {
  const { alphaDeg, betaDeg, airspeedMps } = t.grid;
  return (
    alphaDeg[0] === -180 &&
    alphaDeg[alphaDeg.length - 1] === 180 &&
    betaDeg[0] === -90 &&
    betaDeg[betaDeg.length - 1] === 90 &&
    (airspeedMps[0] ?? 0) > 0
  );
}

/** What the browser shows about the bake (`AircraftMessage.aero`). */
export function aeroInfo(bake: AeroBake): AeroInfo {
  if (bake.status === "none") return { level: "none", stale: false };
  return { level: bake.tables.level, stale: bake.status === "stale", solver: bake.tables.solver };
}
