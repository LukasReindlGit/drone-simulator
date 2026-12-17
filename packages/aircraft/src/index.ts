// Aircraft file: schema, parse, validate, migrate, serialize. No I/O: the caller reads and writes
// `aircraft.yaml`. See docs/07-architecture.md section 6.
import { partSchema } from "@drone-sim/catalog";
import { parseDocument, stringify } from "yaml";
import { z } from "zod";

export const AIRCRAFT_FORMAT = "drone-sim/aircraft";

const name = z.string().min(1);
// The length is checked first: a bare tuple reports a missing element instead of the length.
const vec3 = z
  .array(z.unknown())
  .length(3, "expected 3 numbers")
  .pipe(z.tuple([z.number(), z.number(), z.number()]));

/** A part placed freely (position and rotation) or in a slot of the skeleton. */
const mountSchema = z
  .strictObject({
    id: name,
    part: name,
    slot: name.optional(),
    position_m: vec3.optional(),
    rotation_deg: vec3.optional(),
  })
  .superRefine((m, ctx) => {
    if ((m.slot === undefined) === (m.position_m === undefined)) {
      ctx.addIssue({ code: "custom", message: "expected exactly one of slot or position_m" });
    }
    if (m.slot !== undefined && m.rotation_deg !== undefined) {
      ctx.addIssue({
        code: "custom",
        path: ["rotation_deg"],
        message: "not allowed with slot: the slot defines the orientation",
      });
    }
  });

/** Schema of the newest version. Keys are the file's keys, with their unit suffixes. */
export const aircraftSchema = z
  .strictObject({
    format: z.literal(AIRCRAFT_FORMAT),
    version: z.literal(1),
    name,
    skeleton: z.strictObject({
      template: name,
      // Checked strictly against the template's own schema by `design`.
      params: z.record(z.string(), z.unknown()),
    }),
    parts: z.record(name, partSchema),
    mounts: z.array(mountSchema),
    skin: z
      .strictObject({
        file: name,
        modeled_against: name.optional(),
        print: z
          .strictObject({
            material: name,
            walls: z.int().positive(),
            infill: z.number().min(0).max(1),
          })
          .optional(),
      })
      .optional(),
    firmware: z.strictObject({
      profile: name,
      param_overrides: z.record(name, z.number()).optional(),
    }),
    extensions: z.record(z.string(), z.unknown()).optional(),
  })
  .superRefine((a, ctx) => {
    const ids = new Set<string>();
    a.mounts.forEach((m, i) => {
      if (ids.has(m.id)) {
        ctx.addIssue({
          code: "custom",
          path: ["mounts", i, "id"],
          message: `duplicate mount id "${m.id}"`,
        });
      }
      ids.add(m.id);
      if (!Object.hasOwn(a.parts, m.part)) {
        ctx.addIssue({
          code: "custom",
          path: ["mounts", i, "part"],
          message: `no part "${m.part}" in parts`,
        });
      }
    });
  });

export type Aircraft = z.infer<typeof aircraftSchema>;
export type Mount = Aircraft["mounts"][number];

/** One rejected value: where it is, e.g. `mounts[0].position_m`, and why. */
export interface AircraftIssue {
  path: string;
  message: string;
}

export class AircraftFileError extends Error {
  constructor(readonly issues: readonly AircraftIssue[]) {
    super(issues.map((i) => (i.path ? `${i.path}: ${i.message}` : i.message)).join("\n"));
    this.name = "AircraftFileError";
  }
}

export function formatPath(path: readonly PropertyKey[]): string {
  return path.reduce<string>(
    (out, key) =>
      typeof key === "number" ? `${out}[${key}]` : out ? `${out}.${String(key)}` : String(key),
    "",
  );
}

/** Turns zod issues into path-specific issues. An unknown key is reported at its own path. */
export function issuesFromZod(
  error: z.ZodError,
  prefix: readonly PropertyKey[] = [],
): AircraftIssue[] {
  return error.issues.flatMap((issue) => {
    const path = [...prefix, ...issue.path];
    if (issue.code === "unrecognized_keys") {
      return issue.keys.map((key) => ({
        path: formatPath([...path, key]),
        message: "unknown key",
      }));
    }
    return [{ path: formatPath(path), message: issue.message }];
  });
}

/**
 * A pure step from version `from` to `from + 1`. It gets the document as parsed, before any
 * validation, and returns the new document; the runner sets `version`.
 */
export interface Migration {
  from: number;
  migrate(doc: Record<string, unknown>): Record<string, unknown>;
}

/** The migration chain. Empty while version 1 is the only version. */
export const MIGRATIONS: readonly Migration[] = [];
export const CURRENT_VERSION = 1;

/** Brings a parsed document to `target` by running the chain. Refuses newer versions. */
export function migrateDocument(
  doc: unknown,
  migrations: readonly Migration[] = MIGRATIONS,
  target: number = CURRENT_VERSION,
): Record<string, unknown> {
  if (typeof doc !== "object" || doc === null || Array.isArray(doc)) {
    throw new AircraftFileError([{ path: "", message: "expected a mapping at the top level" }]);
  }
  let current = doc as Record<string, unknown>;
  if (current.format !== AIRCRAFT_FORMAT) {
    throw new AircraftFileError([{ path: "format", message: `expected "${AIRCRAFT_FORMAT}"` }]);
  }
  let version = current.version;
  if (typeof version !== "number" || !Number.isSafeInteger(version)) {
    throw new AircraftFileError([{ path: "version", message: "expected an integer" }]);
  }
  if (version > target) {
    throw new AircraftFileError([
      {
        path: "version",
        message: `file has version ${version}, but this program only knows up to ${target}; update it to open this aircraft`,
      },
    ]);
  }
  while ((version as number) < target) {
    const step = migrations.find((m) => m.from === version);
    if (!step) {
      throw new AircraftFileError([
        { path: "version", message: `no migration from version ${String(version)}` },
      ]);
    }
    version = step.from + 1;
    current = { ...step.migrate(structuredClone(current)), version };
  }
  return current;
}

/**
 * Parses, migrates and validates the text of an `aircraft.yaml`. Returns a complete aircraft or
 * throws `AircraftFileError`. Template parameters and slots are checked by `design`.
 */
export function parseAircraft(text: string): Aircraft {
  const yamlDoc = parseDocument(text);
  if (yamlDoc.errors.length > 0) {
    throw new AircraftFileError(
      yamlDoc.errors.map((e) => ({ path: "", message: `invalid YAML: ${e.message}` })),
    );
  }
  let raw: unknown;
  try {
    raw = yamlDoc.toJS();
  } catch (e) {
    throw new AircraftFileError([{ path: "", message: `invalid YAML: ${String(e)}` }]);
  }
  const result = aircraftSchema.safeParse(migrateDocument(raw));
  if (!result.success) throw new AircraftFileError(issuesFromZod(result.error));
  return result.data;
}

/** The text of an `aircraft.yaml` in the newest version. Validates first. */
export function serializeAircraft(aircraft: Aircraft): string {
  const result = aircraftSchema.safeParse(aircraft);
  if (!result.success) throw new AircraftFileError(issuesFromZod(result.error));
  return stringify(result.data);
}
