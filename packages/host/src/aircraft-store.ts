// File access for aircraft directories and the catalog. The formats themselves live in
// `aircraft`, `catalog` and `design`, which do no I/O. See docs/07-architecture.md section 6.
import { readdir, readFile } from "node:fs/promises";
import { join } from "node:path";
import { Catalog } from "@drone-sim/catalog";
import { type LoadedAircraft, loadAircraft } from "@drone-sim/design";

/** Loads `<dir>/aircraft.yaml`. Throws `AircraftFileError` if the file is not a valid aircraft. */
export async function loadAircraftDirectory(dir: string): Promise<LoadedAircraft> {
  return loadAircraft(await readFile(join(dir, "aircraft.yaml"), "utf8"));
}

/** Loads all `*.yaml` files of a catalog directory into one catalog. */
export async function loadCatalogDirectory(dir: string): Promise<Catalog> {
  const names = (await readdir(dir)).filter((n) => n.endsWith(".yaml")).sort();
  return Catalog.parse(await Promise.all(names.map((n) => readFile(join(dir, n), "utf8"))));
}
