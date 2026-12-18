// The SimModel compiler and the design warnings: a loaded aircraft (plus, optionally, the printed
// structure's mass properties from the mass bake) → the flat, numeric SimModel that physics flies.
// No I/O. Contract: docs/07-architecture.md section 3.
import { AircraftFileError } from "@drone-sim/aircraft";
import { smallestStaticMargin } from "./aero-analysis.js";
import type { AeroTables } from "./aero-tables.js";
import { flapActuators } from "./flaps.js";
import { aircraftMass, fileStructureMass, type MassProperties } from "./mass.js";
import { washedAreas, wingAreaM2 } from "./prop-wash.js";
import { rotorCurves } from "./propulsion.js";
import type { BatteryModel, ContactPoint, Curve, Rotor, SimModel, Vec3 } from "./sim-model.js";
import type { LoadedAircraft } from "./templates.js";

/** Standard gravity, m/s² (3rd CGPM, 1901). The default for the thrust-to-weight warning. */
const STANDARD_GRAVITY_MPS2 = 9.80665;
/**
 * Air density of the ISA at sea level, kg/m³ (ISO 2533:1975), the density the quick bake assumes.
 * The default for the stall speed behind the neutral-point warning.
 */
const ISA_SEA_LEVEL_DENSITY_KG_M3 = 1.225;

/**
 * Open-circuit voltage of one LiPo cell over the state of charge: 4.2 V full, the charge end
 * voltage of LiCoO₂ cells, down to 3.3 V empty, with the flat middle part of the discharge curve
 * between 10 % and 90 %. Named approximation: a typical shape, not a measurement of a pack. The
 * battery voltage only drives the reported voltage: the thrust curves do not depend on it.
 */
const LIPO_CELL_OCV_V: Curve = [
  [0, 3.3],
  [0.1, 3.6],
  [0.9, 4.05],
  [1, 4.2],
];
/**
 * Internal resistance of one cell, Ω. Placeholder of the order of a hobby LiPo cell, not a
 * measurement: the battery schema has no resistance yet.
 */
const LIPO_CELL_RESISTANCE_OHM = 0.01;

/**
 * Ground contact material of every contact point. Placeholder values of a stiff printed or foam
 * wingtip on hard ground (a 0.7 kg aircraft on four points sinks under 1 mm), not measurements:
 * the aircraft file has no contact materials yet.
 */
const CONTACT_MATERIAL = { stiffnessNPerM: 2000, dampingNsPerM: 30, frictionCoefficient: 0.5 };

export interface DesignWarning {
  code:
    | "thrust-to-weight"
    | "cg-outside-rotors"
    | "cg-behind-neutral-point"
    | "test-cells"
    | "test-range";
  /** Where in the aircraft file the cause is, if one place is. */
  path?: string;
  message: string;
}

export interface CompileOptions {
  /**
   * The printed structure, from the mass bake. It replaces the file's hand-entered `structure`.
   * Without either, only the parts have mass.
   */
  structure?: MassProperties;
  /**
   * The aero bake's tables (#14, #15). With them the model gets aerodynamics (`SimModel.aero`):
   * the tables plus the wing area in each propeller's slipstream (`washedAreas`). Without them the
   * airframe feels no aerodynamic force. Whether they fit this skeleton is the caller's check (the
   * host compares input hashes, packages/host/src/aero-bake.ts).
   */
  aero?: AeroTables;
  /** For the thrust-to-weight and neutral-point warnings, m/s². Standard gravity by default. */
  gravityMps2?: number;
  /** For the neutral-point warning's stall speed, kg/m³. ISA sea level by default. */
  airDensityKgPerM3?: number;
}

export interface CompiledAircraft {
  model: SimModel;
  /** Shown before flight. Flying is still allowed: finding out is the point. */
  warnings: DesignWarning[];
}

/**
 * Compiles a loaded aircraft into a SimModel: mass properties (`aircraftMass`), a rotor for every
 * propulsion part in a motor slot (`rotorCurves`), a flap actuator for every servo in a flap slot
 * (`flapActuators`), the skeleton's contact points and the mounted battery. Throws
 * `AircraftFileError` for an aircraft that cannot be compiled: no battery or more than one, or a
 * propulsion test that gives no thrust.
 */
export function compileAircraft(
  loaded: LoadedAircraft,
  options: CompileOptions = {},
): CompiledAircraft {
  const { aircraft, skeleton } = loaded;
  const mass = aircraftMass(loaded, options.structure ?? fileStructureMass(loaded));
  const warnings: DesignWarning[] = [];

  const batteries = aircraft.mounts.flatMap((m) => {
    const part = aircraft.parts[m.part];
    return part?.kind === "battery" ? [part] : [];
  });
  const [pack] = batteries;
  if (pack === undefined || batteries.length > 1) {
    const message =
      pack === undefined ? "no battery is mounted" : "exactly one battery must be mounted";
    throw new AircraftFileError([{ path: "mounts", message }]);
  }
  const battery: BatteryModel = {
    capacityAh: pack.capacity_ah,
    openCircuitVoltageV: LIPO_CELL_OCV_V.map(([soc, v]) => [soc, v * pack.cells]),
    internalResistanceOhm: LIPO_CELL_RESISTANCE_OHM * pack.cells,
  };

  const rotors: Rotor[] = [];
  aircraft.mounts.forEach((mount) => {
    const part = aircraft.parts[mount.part];
    const slot = skeleton.slots.find((s) => s.id === mount.slot);
    if (part?.kind !== "propulsion" || slot?.kind !== "motor") return;
    const path = `parts.${mount.part}`;
    rotors.push({
      actuatorId: slot.actuatorId,
      positionBody: slot.positionBody,
      thrustAxisBody: slot.thrustAxisBody,
      spin: slot.spin,
      propDiameterM: part.prop_diameter_m,
      ...rotorCurves(part, path),
    });
    if (part.test.cells !== pack.cells && !warnings.some((w) => w.path === `${path}.test.cells`)) {
      warnings.push({
        code: "test-cells",
        path: `${path}.test.cells`,
        message: `the thrust test ran on ${part.test.cells} cells, the battery has ${pack.cells}: the thrust curve does not fit this battery`,
      });
    }
    const last = part.test.points[part.test.points.length - 1];
    if (
      part.test.points.length > 1 &&
      last !== undefined &&
      last[0] < 1 &&
      !warnings.some((w) => w.path === `${path}.test.points`)
    ) {
      warnings.push({
        code: "test-range",
        path: `${path}.test.points`,
        message: `the thrust test ends at throttle ${last[0]}: above it the thrust is held at ${last[1]} N`,
      });
    }
  });

  const flaps = flapActuators(loaded, rotors);
  const model: SimModel = {
    massKg: mass.massKg,
    cgBody: mass.cgBody,
    inertiaBody: mass.inertiaBody,
    rotors,
    contacts: skeleton.contacts.map(
      (c): ContactPoint => ({ kind: c.kind, positionBody: c.positionBody, ...CONTACT_MATERIAL }),
    ),
    battery,
    ...(options.aero && {
      aero: {
        tables: options.aero,
        panelAreaM2: wingAreaM2(skeleton.wings),
        washed: washedAreas(skeleton.wings, rotors),
      },
    }),
    ...(flaps.length > 0 && { flaps }),
  };
  warnings.push(...designWarnings(model, options.gravityMps2, options.airDensityKgPerM3));
  return { model, warnings };
}

/** Compiles and returns only the model; see `compileAircraft`. */
export function compileSimModel(loaded: LoadedAircraft, options: CompileOptions = {}): SimModel {
  return compileAircraft(loaded, options).model;
}

/** Last y of a curve at or below x, which is the curve's value at x for x beyond its points. */
function valueAt(curve: Curve, x: number): number {
  let y = 0;
  for (const [cx, cy] of curve) {
    if (cx > x) break;
    y = cy;
  }
  return y;
}

/**
 * Static thrust at full command over weight: |Σ Tᵢ(1)·aᵢ| / (m·g), with Tᵢ(1) the thrust curve's
 * value at command 1 and aᵢ the thrust axis. Below 1 the rotors cannot lift the aircraft.
 */
export function thrustToWeight(model: SimModel, gravityMps2 = STANDARD_GRAVITY_MPS2): number {
  const total = model.rotors.reduce<Vec3>(
    (sum, r) => {
      const t = valueAt(r.thrustCurveN, 1);
      return [
        sum[0] + t * r.thrustAxisBody[0],
        sum[1] + t * r.thrustAxisBody[1],
        sum[2] + t * r.thrustAxisBody[2],
      ];
    },
    [0, 0, 0],
  );
  return Math.hypot(...total) / (model.massKg * gravityMps2);
}

const AXIS_TOLERANCE = 1e-9;

/**
 * Whether the rotors can hold the CG in hover. With all thrust axes parallel to a, the thrusts
 * Tᵢ ≥ 0 balance the weight's moment only if Σ Tᵢ·(pᵢ - c) × a = 0, i.e. if the CG's projection
 * onto the plane normal to a is a convex combination of the rotors' projections: it must lie
 * inside their convex hull (static moment balance; a stopped motor cannot pull). The interior is
 * required: on an edge the balance needs a motor at zero thrust, which leaves no control margin.
 * Returns undefined where this test does not apply: axes not all parallel, or fewer than three
 * rotors off one line (one rotor or a twin cannot balance two axes by thrust alone, whatever the
 * CG; such aircraft hold hover attitude with control surfaces).
 */
export function cgInsideRotors(model: SimModel): boolean | undefined {
  const [first] = model.rotors;
  if (first === undefined) return undefined;
  const a = first.thrustAxisBody;
  // Same direction, not only the same line: opposed rotors do not carry the weight together.
  const parallel = model.rotors.every((r) => dot(r.thrustAxisBody, a) > 1 - AXIS_TOLERANCE);
  if (!parallel) return undefined;
  // An orthonormal basis (u, v) of the plane normal to a.
  const helper: Vec3 = Math.abs(a[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
  const u = normalize(cross(a, helper));
  const v = cross(a, u);
  const project = (p: Vec3): [number, number] => {
    const d: Vec3 = [p[0] - model.cgBody[0], p[1] - model.cgBody[1], p[2] - model.cgBody[2]];
    return [dot(d, u), dot(d, v)];
  };
  // In this plane the CG is the origin.
  const hull = convexHull(model.rotors.map((r) => project(r.positionBody)));
  if (hull.length < 3) return undefined;
  const size = Math.max(...hull.map(([x, y]) => Math.hypot(x, y)));
  return hull.every((p, i) => {
    const q = hull[(i + 1) % hull.length] ?? p;
    // Counter-clockwise hull: the origin is strictly left of every edge p → q.
    return (q[0] - p[0]) * -p[1] - (q[1] - p[1]) * -p[0] > 1e-9 * size * size;
  });
}

/**
 * Thrust-to-weight and CG warnings of a compiled model. With aero tables (`SimModel.aero`) also
 * the CG against the neutral point in wing-borne flight (`smallestStaticMargin`, #36): behind it
 * the aircraft is statically unstable on its wings and only flies while the flight controller
 * holds it, with less control left for anything else.
 */
export function designWarnings(
  model: SimModel,
  gravityMps2 = STANDARD_GRAVITY_MPS2,
  airDensityKgPerM3 = ISA_SEA_LEVEL_DENSITY_KG_M3,
): DesignWarning[] {
  const warnings: DesignWarning[] = [];
  const ratio = thrustToWeight(model, gravityMps2);
  if (ratio <= 1) {
    warnings.push({
      code: "thrust-to-weight",
      message: `thrust-to-weight ${ratio.toFixed(2)}: the rotors cannot lift the aircraft`,
    });
  }
  if (cgInsideRotors(model) === false) {
    warnings.push({
      code: "cg-outside-rotors",
      message: "the CG is not inside the rotors' footprint: in hover the motors cannot balance it",
    });
  }
  if (model.aero !== undefined) {
    const weightN = model.massKg * gravityMps2;
    const sm = smallestStaticMargin(model.aero.tables, model.cgBody[0], weightN, airDensityKgPerM3);
    if (sm.margin < 0) {
      const behindCm = (sm.neutralPointX - model.cgBody[0]) * 100;
      warnings.push({
        code: "cg-behind-neutral-point",
        message: `the CG (x ${model.cgBody[0].toFixed(3)} m) is ${behindCm.toFixed(1)} cm behind the neutral point (x ${sm.neutralPointX.toFixed(3)} m at ${sm.airspeedMps} m/s), static margin ${(sm.margin * 100).toFixed(0)} % of the mean chord: statically unstable on its wings, plane flight relies on the flight controller`,
      });
    }
  }
  return warnings;
}

function dot(a: Vec3, b: Vec3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

function cross(a: Vec3, b: Vec3): Vec3 {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

function normalize(a: Vec3): Vec3 {
  const n = Math.hypot(...a);
  return [a[0] / n, a[1] / n, a[2] / n];
}

/**
 * Convex hull of 2D points, counter-clockwise, without collinear points (Andrew's monotone chain:
 * A. M. Andrew, "Another efficient algorithm for convex hulls in two dimensions", Information
 * Processing Letters 9 (1979) 216-219).
 */
function convexHull(points: readonly [number, number][]): [number, number][] {
  const sorted = [...points].sort((p, q) => p[0] - q[0] || p[1] - q[1]);
  if (sorted.length < 3) return sorted;
  const turn = (o: [number, number], a: [number, number], b: [number, number]) =>
    (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const half = (pts: [number, number][]) => {
    const out: [number, number][] = [];
    for (const p of pts) {
      while (out.length >= 2) {
        const a = out[out.length - 2] as [number, number];
        const b = out[out.length - 1] as [number, number];
        if (turn(a, b, p) > 0) break;
        out.pop();
      }
      out.push(p);
    }
    out.pop();
    return out;
  };
  return [...half(sorted), ...half([...sorted].reverse())];
}
