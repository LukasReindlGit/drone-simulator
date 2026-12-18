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

/** Relative tolerance of the inertia checks, against rounding in hand-entered values. */
const INERTIA_TOLERANCE = 1e-9;

/**
 * Whether a symmetric 3×3 inertia tensor I can belong to a real body. With
 * Σ = tr(I)/2·E - I, the body's second moment of mass ∫ r·rᵀ dm about the CG, I is physical
 * if and only if Σ is positive semidefinite (Traversaro, Brossette, Escande, Nori, "Identification
 * of fully physical consistent inertial parameters using optimization on manifolds", IROS 2016,
 * section III). For a diagonal I that is Iᵢ ≥ 0 and the triangle inequalities Iₓ ≤ I_y + I_z, ...
 * Checked by Sylvester's criterion for semidefinite matrices: every principal minor of Σ ≥ 0.
 */
export function inertiaIsPhysical(inertia: readonly (readonly number[])[]): boolean {
  const at = (r: number, c: number) => inertia[r]?.[c] ?? Number.NaN;
  const scale = Math.max(...[0, 1, 2].flatMap((r) => [0, 1, 2].map((c) => Math.abs(at(r, c)))));
  const tol = INERTIA_TOLERANCE * scale;
  const trace = at(0, 0) + at(1, 1) + at(2, 2);
  const s = (r: number, c: number) => (r === c ? trace / 2 : 0) - at(r, c);
  const minor2 = (a: number, b: number) => s(a, a) * s(b, b) - s(a, b) * s(b, a);
  const det =
    s(0, 0) * (s(1, 1) * s(2, 2) - s(1, 2) * s(2, 1)) -
    s(0, 1) * (s(1, 0) * s(2, 2) - s(1, 2) * s(2, 0)) +
    s(0, 2) * (s(1, 0) * s(2, 1) - s(1, 1) * s(2, 0));
  return (
    [0, 1, 2].every((k) => s(k, k) >= -tol) &&
    [minor2(0, 1), minor2(0, 2), minor2(1, 2)].every((m) => m >= -tol * scale) &&
    det >= -tol * scale * scale
  );
}

/**
 * The printed structure's mass properties, entered by hand until the mass bake exists
 * (docs/08-aerodynamics-and-mass.md): its mass, its CG (FRD from the nose datum) and, optionally,
 * its inertia tensor about that CG in body axes. Without the tensor it counts as a point mass.
 */
const structureSchema = z
  .strictObject({
    mass_kg: z.number().positive(),
    cg_m: vec3,
    inertia_kg_m2: z
      .array(z.unknown())
      .length(3, "expected 3 rows")
      .pipe(z.tuple([vec3, vec3, vec3]))
      .optional(),
  })
  .superRefine((s, ctx) => {
    const inertia = s.inertia_kg_m2;
    // zod runs this refinement even when the shape is already rejected: check only a 3 × 3.
    const wellFormed =
      Array.isArray(inertia) &&
      inertia.length === 3 &&
      inertia.every((row) => Array.isArray(row) && row.length === 3 && row.every(Number.isFinite));
    if (inertia === undefined || !wellFormed) return;
    const scale = Math.max(...inertia.flat().map(Math.abs));
    for (const [r, c] of [
      [0, 1],
      [0, 2],
      [1, 2],
    ] as const) {
      if (Math.abs(inertia[r][c] - inertia[c][r]) > INERTIA_TOLERANCE * scale) {
        ctx.addIssue({
          code: "custom",
          path: ["inertia_kg_m2", r, c],
          message: `must equal inertia_kg_m2[${c}][${r}]: an inertia tensor is symmetric`,
        });
        return;
      }
    }
    if (!inertiaIsPhysical(inertia)) {
      ctx.addIssue({
        code: "custom",
        path: ["inertia_kg_m2"],
        message:
          "no real body has this inertia: the moments must be positive and each at most the sum of the other two",
      });
    }
  });

/**
 * A part placed freely (position and rotation) or in a slot of the skeleton. `deflection_deg`
 * (added in #35 without a version bump) belongs to a servo in a flap slot: how far the linkage
 * lets the flap move, [most negative, most positive], degrees about the hinge line (positive is
 * right-handed about the hinge from root to tip). Whether the slot is a flap slot is checked by
 * `design`, which knows the skeleton.
 */
const mountSchema = z
  .strictObject({
    id: name,
    part: name,
    slot: name.optional(),
    position_m: vec3.optional(),
    rotation_deg: vec3.optional(),
    deflection_deg: z
      .array(z.unknown())
      .length(2, "expected 2 numbers")
      .pipe(z.tuple([z.number().gt(-90).lt(0), z.number().gt(0).lt(90)]))
      .optional(),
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
    if (m.slot === undefined && m.deflection_deg !== undefined) {
      ctx.addIssue({
        code: "custom",
        path: ["deflection_deg"],
        message: "only for a servo in a flap slot",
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
    // Added in #27 without a version bump: optional, so every older file stays valid.
    structure: structureSchema.optional(),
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
