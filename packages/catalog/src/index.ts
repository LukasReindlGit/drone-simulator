// Parts catalog: schemas of the parts and lookup in the YAML files under ../data. No I/O: the
// caller reads the files. See docs/07-architecture.md section 3.
import { parse } from "yaml";
import { z } from "zod";

const positive = z.number().positive();
const size = z.tuple([positive, positive, positive]);

/** Datasheet values of a battery pack. `size_m` is length, width, height. */
const batteryShape = {
  kind: z.literal("battery"),
  mass_kg: positive,
  size_m: size,
  capacity_ah: positive,
  cells: z.int().positive(),
  nominal_voltage_v: positive,
  discharge_c: positive,
};

/** A motor with one propeller and the published static test of exactly that combination. */
const propulsionShape = {
  kind: z.literal("propulsion"),
  mass_kg: positive,
  size_m: size.optional(),
  kv_rpm_per_v: positive,
  prop_diameter_m: positive,
  test: z.strictObject({
    cells: z.int().positive(),
    /** [throttle 0..1, static thrust N, current A], ascending throttle. */
    points: z
      .array(z.tuple([z.number().min(0).max(1), z.number().min(0), z.number().min(0)]))
      // One point is allowed: often only the full-throttle value of a test can be trusted.
      .min(1)
      .refine((p) => p.every((row, i) => i === 0 || row[0] > (p[i - 1]?.[0] ?? 0)), {
        message: "throttle must be strictly ascending",
      }),
  }),
};

/**
 * A servo that drives a control surface (#35), mounted in a flap slot of the skeleton.
 * `speed_s_per_60deg` is the datasheet's no-load speed: the time for 60° of travel.
 */
const servoShape = {
  kind: z.literal("servo"),
  mass_kg: positive,
  size_m: size.optional(),
  speed_s_per_60deg: positive,
};

/** Any other part that only contributes mass at its mount (flight controller, GPS, ...). */
const componentShape = {
  kind: z.literal("component"),
  mass_kg: positive,
  size_m: size.optional(),
};

/**
 * A part as an aircraft file stores it: a snapshot of the catalog values. `catalog` is the id it
 * was copied from, and is absent for a part the user entered by hand.
 */
const snapshotKey = { catalog: z.string().min(1).optional() };
export const partSchema = z.discriminatedUnion("kind", [
  z.strictObject({ ...snapshotKey, ...batteryShape }),
  z.strictObject({ ...snapshotKey, ...propulsionShape }),
  z.strictObject({ ...snapshotKey, ...servoShape }),
  z.strictObject({ ...snapshotKey, ...componentShape }),
]);
export type Part = z.infer<typeof partSchema>;

const entryKeys = {
  id: z.string().min(1),
  name: z.string().min(1),
  /** Where the values were read, and when. */
  sources: z
    .array(z.strictObject({ url: z.url(), retrieved: z.iso.date() }))
    .min(1, "every catalog entry needs a source"),
  /** Known gaps and doubts about the published values. */
  notes: z.array(z.string().min(1)).optional(),
};
export const catalogEntrySchema = z.discriminatedUnion("kind", [
  z.strictObject({ ...entryKeys, ...batteryShape }),
  z.strictObject({ ...entryKeys, ...propulsionShape }),
  z.strictObject({ ...entryKeys, ...servoShape }),
  z.strictObject({ ...entryKeys, ...componentShape }),
]);
export type CatalogEntry = z.infer<typeof catalogEntrySchema>;

const catalogFileSchema = z.strictObject({ parts: z.array(catalogEntrySchema) });

export class Catalog {
  readonly #entries: ReadonlyMap<string, CatalogEntry>;

  constructor(entries: readonly CatalogEntry[]) {
    const map = new Map<string, CatalogEntry>();
    for (const entry of entries) {
      if (map.has(entry.id)) throw new Error(`duplicate catalog id "${entry.id}"`);
      map.set(entry.id, entry);
    }
    this.#entries = map;
  }

  /** Builds a catalog from the texts of catalog YAML files. */
  static parse(texts: readonly string[]): Catalog {
    return new Catalog(texts.flatMap((text) => catalogFileSchema.parse(parse(text)).parts));
  }

  list(kind?: CatalogEntry["kind"]): CatalogEntry[] {
    return [...this.#entries.values()].filter((e) => kind === undefined || e.kind === kind);
  }

  get(id: string): CatalogEntry {
    const entry = this.#entries.get(id);
    if (!entry) throw new Error(`no catalog part "${id}"`);
    return entry;
  }

  /** The values of a catalog part, as an aircraft file stores them. */
  snapshot(id: string): Part {
    const { id: catalog, name: _name, sources: _sources, notes: _notes, ...values } = this.get(id);
    return partSchema.parse({ catalog, ...values });
  }
}
