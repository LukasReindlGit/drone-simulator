// The aero bake's cache: tables are stored in the aircraft directory under `baked/`, keyed by a hash
// of everything that went into them. Staleness is a hash mismatch (docs/08-aerodynamics-and-mass.md).
import { createHash } from "node:crypto";
import { mkdir, readFile, rename, writeFile } from "node:fs/promises";
import { join } from "node:path";
import type { AeroGeometry } from "./geometry.js";
import { type AeroGrid, type AeroSolver, type AeroTables, checkTables } from "./tables.js";

/** JSON with object keys sorted at every level, so equal inputs always give equal text. */
export function canonicalJson(value: unknown): string {
  return JSON.stringify(value, (_key, v: unknown) =>
    v !== null && typeof v === "object" && !Array.isArray(v)
      ? Object.fromEntries(Object.entries(v).sort(([a], [b]) => (a < b ? -1 : a > b ? 1 : 0)))
      : v,
  );
}

/** SHA-256 over the geometry, the grid and the solver's id, as hex. */
export function aeroInputHash(geometry: AeroGeometry, grid: AeroGrid, solverId: string): string {
  return createHash("sha256")
    .update(canonicalJson({ geometry, grid, solver: solverId }))
    .digest("hex");
}

/** Where the tables for this hash live: `<aircraft dir>/baked/aero-<first 16 hex digits>.json`. */
export function aeroTablesPath(aircraftDir: string, inputHash: string): string {
  return join(aircraftDir, "baked", `aero-${inputHash.slice(0, 16)}.json`);
}

/**
 * The tables for this geometry, grid and solver: read from `baked/` if a bake with the same input
 * hash is there, otherwise solved and written there (through a temporary file and a rename, so a
 * crash never leaves half a file under the final name). `cached` says which.
 */
export async function bakeAero(
  aircraftDir: string,
  geometry: AeroGeometry,
  grid: AeroGrid,
  solver: AeroSolver,
): Promise<{ tables: AeroTables; path: string; cached: boolean }> {
  const inputHash = aeroInputHash(geometry, grid, solver.id);
  const path = aeroTablesPath(aircraftDir, inputHash);
  let text: string | undefined;
  try {
    text = await readFile(path, "utf8");
  } catch (e) {
    if ((e as NodeJS.ErrnoException).code !== "ENOENT") throw e;
  }
  if (text !== undefined) {
    const tables = JSON.parse(text) as AeroTables;
    if (tables.inputHash === inputHash) {
      checkTables(tables);
      return { tables, path, cached: true };
    }
  }
  const tables = await solver.solve(geometry, grid, inputHash);
  if (tables.inputHash !== inputHash) {
    throw new Error(`aero solver ${solver.id} returned tables for another input hash`);
  }
  checkTables(tables);
  await mkdir(join(aircraftDir, "baked"), { recursive: true });
  const temporary = `${path}.${process.pid}.tmp`;
  await writeFile(temporary, `${JSON.stringify(tables)}\n`);
  await rename(temporary, path);
  return { tables, path, cached: false };
}
