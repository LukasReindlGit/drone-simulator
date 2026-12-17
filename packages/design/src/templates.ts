// Skeleton templates: code that expands the parameters stored in an aircraft file into wings and
// slots. Geometry only, no forces and no masses. Body frame FRD in cruise, origin at the nose
// datum, SI units and radians. See docs/07-architecture.md sections 5 and 6.
import {
  type Aircraft,
  AircraftFileError,
  type AircraftIssue,
  issuesFromZod,
  parseAircraft,
} from "@drone-sim/aircraft";
import { z } from "zod";
import type { Vec3 } from "./sim-model.js";

export interface Wing {
  id: string;
  /** Leading and trailing edge at the centreline and at the tip, m. */
  rootLeadingEdge: Vec3;
  rootTrailingEdge: Vec3;
  tipLeadingEdge: Vec3;
  tipTrailingEdge: Vec3;
}

export interface MotorSlot {
  id: string;
  kind: "motor";
  positionBody: Vec3;
  /** Unit vector: the direction in which the thrust pushes the airframe. */
  thrustAxisBody: Vec3;
  /** Sense of rotation about `thrustAxisBody`, as `Rotor.spin`. */
  spin: 1 | -1;
}

export interface Skeleton {
  wings: readonly Wing[];
  slots: readonly MotorSlot[];
}

const positive = z.number().positive();

const xWingParams = z
  .strictObject({
    /** Tip to opposite tip, through the centreline. */
    span_m: positive,
    root_chord_m: positive,
    tip_chord_m: positive,
    /** Angle between the two wings on either side of the belly (+z). 90 is a regular X. */
    x_angle_deg: z.number().gt(0).lt(180),
    /** Distance of each motor axis from the centreline, along its wing. */
    motor_radius_m: positive,
    /** How far behind the nose the thrust acts. */
    motor_setback_m: z.number().min(0),
    /** How far behind the nose the root leading edge is. */
    wing_setback_m: z.number().min(0),
  })
  .superRefine((p, ctx) => {
    if (p.tip_chord_m > p.root_chord_m) {
      ctx.addIssue({
        code: "custom",
        path: ["tip_chord_m"],
        message: "must not exceed root_chord_m",
      });
    }
    if (p.motor_radius_m > p.span_m / 2) {
      ctx.addIssue({
        code: "custom",
        path: ["motor_radius_m"],
        message: "must not exceed span_m / 2",
      });
    }
  });

function expandXWingTailsitter(p: z.infer<typeof xWingParams>): Skeleton {
  const half = ((p.x_angle_deg / 2) * Math.PI) / 180;
  // The four arms as (sign of y, sign of z), in the order of ArduPilot's quad X motor numbers in
  // the tailsitter's copter frame (copter front = body +z), with the spin of each motor. Source:
  // AP_MotorsMatrix quad X, as verified in docs/07-architecture.md section 14.
  const arms = [
    { y: 1, z: 1, spin: 1 },
    { y: -1, z: -1, spin: 1 },
    { y: -1, z: 1, spin: -1 },
    { y: 1, z: -1, spin: -1 },
  ] as const;
  const at = (x: number, radius: number, arm: (typeof arms)[number]): Vec3 => [
    x,
    arm.y * radius * Math.sin(half),
    arm.z * radius * Math.cos(half),
  ];
  const rootLe = -p.wing_setback_m;
  // Straight trailing edge: the tailsitter stands on the four tips' trailing edges.
  const trailing = rootLe - p.root_chord_m;
  return {
    wings: arms.map((arm, i) => ({
      id: `wing_${i + 1}`,
      rootLeadingEdge: [rootLe, 0, 0],
      rootTrailingEdge: [trailing, 0, 0],
      tipLeadingEdge: at(trailing + p.tip_chord_m, p.span_m / 2, arm),
      tipTrailingEdge: at(trailing, p.span_m / 2, arm),
    })),
    slots: arms.map((arm, i) => ({
      id: `motor_${i + 1}`,
      kind: "motor",
      positionBody: at(-p.motor_setback_m, p.motor_radius_m, arm),
      thrustAxisBody: [1, 0, 0],
      spin: arm.spin,
    })),
  };
}

type Expander = (params: unknown) => Skeleton;

function template<S extends z.ZodType>(schema: S, expand: (params: z.output<S>) => Skeleton) {
  return (params: unknown): Skeleton => {
    const result = schema.safeParse(params);
    if (!result.success) {
      throw new AircraftFileError(issuesFromZod(result.error, ["skeleton", "params"]));
    }
    return expand(result.data);
  };
}

const TEMPLATES: ReadonlyMap<string, Expander> = new Map([
  ["x-wing-tailsitter", template(xWingParams, expandXWingTailsitter)],
]);

/** Expands an aircraft's skeleton. Throws `AircraftFileError` for a bad template or parameters. */
export function expandSkeleton(skeleton: Aircraft["skeleton"]): Skeleton {
  const expand = TEMPLATES.get(skeleton.template);
  if (!expand) {
    throw new AircraftFileError([
      { path: "skeleton.template", message: `unknown template "${skeleton.template}"` },
    ]);
  }
  return expand(skeleton.params);
}

export interface LoadedAircraft {
  aircraft: Aircraft;
  skeleton: Skeleton;
}

/**
 * Loads the text of an `aircraft.yaml` completely: schema and migrations (`aircraft`), then the
 * template's parameters and the slots the mounts refer to. Throws `AircraftFileError`.
 */
export function loadAircraft(text: string): LoadedAircraft {
  const aircraft = parseAircraft(text);
  const skeleton = expandSkeleton(aircraft.skeleton);
  const issues: AircraftIssue[] = [];
  const used = new Set<string>();
  aircraft.mounts.forEach((mount, i) => {
    if (mount.slot === undefined) return;
    const path = `mounts[${i}].slot`;
    const slot = skeleton.slots.find((s) => s.id === mount.slot);
    if (!slot) {
      issues.push({ path, message: `the skeleton has no slot "${mount.slot}"` });
    } else if (used.has(slot.id)) {
      issues.push({ path, message: `slot "${slot.id}" is already taken` });
    } else {
      used.add(slot.id);
      if (slot.kind === "motor" && aircraft.parts[mount.part]?.kind !== "propulsion") {
        issues.push({
          path: `mounts[${i}].part`,
          message: `slot "${slot.id}" takes a part of kind propulsion`,
        });
      }
    }
  });
  if (issues.length > 0) throw new AircraftFileError(issues);
  return { aircraft, skeleton };
}
