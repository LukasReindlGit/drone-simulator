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
  /** The actuator that drives a motor in this slot, as `Rotor.actuatorId`. */
  actuatorId: string;
  positionBody: Vec3;
  /** Unit vector: the direction in which the thrust pushes the airframe. */
  thrustAxisBody: Vec3;
  /** Sense of rotation about `thrustAxisBody`, as `Rotor.spin`. */
  spin: 1 | -1;
}

/**
 * Where the servo of a flap goes (#35): a servo part mounted here makes the flap `flapId` an
 * actuator. Its mass sits at the middle of the hinge line.
 */
export interface FlapSlot {
  id: string;
  kind: "flap";
  /** The actuator that drives a servo in this slot, as `FlapActuator.actuatorId`. */
  actuatorId: string;
  /** The flap it moves, as `Flap.id`. */
  flapId: string;
  positionBody: Vec3;
}

export type Slot = MotorSlot | FlapSlot;

/** A point of the airframe that can touch the ground, as `ContactPoint` without the material. */
export interface SkeletonContact {
  /** `gear` is meant to touch the ground, `structure` is not (a crash). */
  kind: "gear" | "structure";
  positionBody: Vec3;
}

/** A round fuselage along body x: a cylinder from the nose point back to the tail point. */
export interface Fuselage {
  noseBody: Vec3;
  tailBody: Vec3;
  diameterM: number;
}

/**
 * A flap on the trailing edge of a wing, as the four corners of its part of the wing: the hinge
 * line (root to tip) takes the place of the leading edge. It moves when a servo is mounted in its
 * slot (`FlapSlot`, #35); without one it stays at neutral.
 */
export interface Flap extends Wing {
  /** The wing it belongs to, as `Wing.id`. */
  wingId: string;
  /** The actuator a servo in its slot drives, as `FlapSlot.actuatorId`. */
  actuatorId: string;
  /** Chord of the flap over the chord of its wing, from the template. */
  chordFraction: number;
}

export interface Skeleton {
  wings: readonly Wing[];
  slots: readonly Slot[];
  contacts: readonly SkeletonContact[];
  /** Left out by templates without a fuselage of their own (the X-wing's small centre pod). */
  fuselage?: Fuselage;
  /** Left out by templates without flaps. */
  flaps?: readonly Flap[];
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

/**
 * The four arms of an X as (sign of y, sign of z), in the order of ArduPilot's quad X motor
 * numbers in the tailsitter's copter frame (copter front = body +z), with the spin of each motor.
 * Source: AP_MotorsMatrix quad X, as verified in docs/07-architecture.md section 14.
 */
const X_ARMS = [
  { y: 1, z: 1, spin: 1 },
  { y: -1, z: -1, spin: 1 },
  { y: -1, z: 1, spin: -1 },
  { y: 1, z: -1, spin: -1 },
] as const;
type XArm = (typeof X_ARMS)[number];

/**
 * A point at body x and `radius` from the centreline along one arm of an X whose arms open
 * `xAngleDeg` around the belly axis (+z): y = ±r·sin(θ/2), z = ±r·cos(θ/2).
 */
function onArm(xAngleDeg: number) {
  const half = ((xAngleDeg / 2) * Math.PI) / 180;
  return (x: number, radius: number, arm: XArm): Vec3 => [
    x,
    arm.y * radius * Math.sin(half),
    arm.z * radius * Math.cos(half),
  ];
}

function expandXWingTailsitter(p: z.infer<typeof xWingParams>): Skeleton {
  const arms = X_ARMS;
  const at = onArm(p.x_angle_deg);
  const rootLe = -p.wing_setback_m;
  // Straight trailing edge: the tailsitter stands on the four tips' trailing edges.
  const trailing = rootLe - p.root_chord_m;
  const wings = arms.map(
    (arm, i): Wing => ({
      id: `wing_${i + 1}`,
      rootLeadingEdge: [rootLe, 0, 0],
      rootTrailingEdge: [trailing, 0, 0],
      tipLeadingEdge: at(trailing + p.tip_chord_m, p.span_m / 2, arm),
      tipTrailingEdge: at(trailing, p.span_m / 2, arm),
    }),
  );
  return {
    wings,
    slots: arms.map(
      (arm, i): MotorSlot => ({
        id: `motor_${i + 1}`,
        kind: "motor",
        actuatorId: `motor${i + 1}`,
        positionBody: at(-p.motor_setback_m, p.motor_radius_m, arm),
        thrustAxisBody: [1, 0, 0],
        spin: arm.spin,
      }),
    ),
    // It stands on the four tips' trailing edges. The nose datum and the tips' leading edges must
    // never touch the ground.
    contacts: [
      ...wings.map((w): SkeletonContact => ({ kind: "gear", positionBody: w.tipTrailingEdge })),
      { kind: "structure", positionBody: [0, 0, 0] },
      ...wings.map((w): SkeletonContact => ({ kind: "structure", positionBody: w.tipLeadingEdge })),
    ],
  };
}

const angle = z.number().gt(0).lt(180);

const xTailParams = z
  .strictObject({
    /** Fuselage: a round body from the nose datum back along -x. */
    body_length_m: positive,
    body_diameter_m: positive,
    /** Main X wing: tip to opposite tip, through the centreline. Fixed, no flaps. */
    wing_span_m: positive,
    wing_root_chord_m: positive,
    wing_tip_chord_m: positive,
    /** Sweep of the leading edge, positive backwards (towards the tail). */
    wing_sweep_deg: z.number().gt(-90).lt(90),
    /** Angle between the two panels on either side of the belly (+z). 90 is a regular X. */
    wing_x_angle_deg: angle,
    /** Where the middle of the root chord sits, as a fraction of the body length from the nose. */
    wing_position: z.number().gt(0).lt(1),
    /** Tail X: tip to opposite tip, through the centreline. A motor sits at each tip. */
    tail_span_m: positive,
    /** Chord of the tail arms; their trailing edge is the end of the body. */
    tail_chord_m: positive,
    /** Angle between the two arms on either side of the belly (+z). 90 is a regular X. */
    tail_x_angle_deg: angle,
    /** Chord of the flap on each tail arm as a fraction of the arm's chord. */
    tail_flap_chord_fraction: z.number().gt(0).lt(1),
  })
  .superRefine((p, ctx) => {
    const issue = (path: string, message: string) =>
      ctx.addIssue({ code: "custom", path: [path], message });
    const radius = p.body_diameter_m / 2;
    if (p.wing_tip_chord_m > p.wing_root_chord_m) {
      issue("wing_tip_chord_m", "must not exceed wing_root_chord_m");
    }
    if (p.wing_span_m / 2 <= radius) issue("wing_span_m", "must exceed body_diameter_m");
    if (p.tail_span_m / 2 <= radius) issue("tail_span_m", "must exceed body_diameter_m");
    const middle = p.wing_position * p.body_length_m;
    if (
      middle - p.wing_root_chord_m / 2 < 0 ||
      middle + p.wing_root_chord_m / 2 > p.body_length_m
    ) {
      issue("wing_position", "the root chord must lie on the body");
    }
    if (p.tail_chord_m >= p.body_length_m) issue("tail_chord_m", "must be shorter than the body");
    // The main X's root must end before the tail X's arms begin.
    if (middle + p.wing_root_chord_m / 2 > p.body_length_m - p.tail_chord_m) {
      issue("wing_position", "the root chord must end ahead of the tail X");
    }
  });

/**
 * The long-body double-X tailsitter of docs/10-airframe-concept.md. A round fuselage from the
 * nose datum back to x = -body_length; a main X wing of four fixed panels whose roots sit on the
 * body surface at `wing_position` of the length; a smaller tail X of four arms flush with the end
 * of the body, each with a flap on its trailing edge and a motor at its tip, all thrusting along
 * the nose. Motor numbers and spins as `X_ARMS`. Standing on its tail, the tail arms' tips are the
 * landing gear; the nose and every other tip are structure, so a belly landing (which touches the
 * main wing's tips first) is a crash.
 */
function expandXTailTailsitter(p: z.infer<typeof xTailParams>): Skeleton {
  const radius = p.body_diameter_m / 2;
  const wingAt = onArm(p.wing_x_angle_deg);
  const tailAt = onArm(p.tail_x_angle_deg);

  const rootLe = -(p.wing_position * p.body_length_m - p.wing_root_chord_m / 2);
  const panel = p.wing_span_m / 2 - radius;
  const tipLe = rootLe - panel * Math.tan((p.wing_sweep_deg * Math.PI) / 180);
  const wings = X_ARMS.map(
    (arm, i): Wing => ({
      id: `wing_${i + 1}`,
      rootLeadingEdge: wingAt(rootLe, radius, arm),
      rootTrailingEdge: wingAt(rootLe - p.wing_root_chord_m, radius, arm),
      tipLeadingEdge: wingAt(tipLe, p.wing_span_m / 2, arm),
      tipTrailingEdge: wingAt(tipLe - p.wing_tip_chord_m, p.wing_span_m / 2, arm),
    }),
  );

  const tailTe = -p.body_length_m;
  const tailLe = tailTe + p.tail_chord_m;
  const hinge = tailTe + p.tail_flap_chord_fraction * p.tail_chord_m;
  const tip = p.tail_span_m / 2;
  const tail = X_ARMS.map(
    (arm, i): Wing => ({
      id: `tail_${i + 1}`,
      rootLeadingEdge: tailAt(tailLe, radius, arm),
      rootTrailingEdge: tailAt(tailTe, radius, arm),
      tipLeadingEdge: tailAt(tailLe, tip, arm),
      tipTrailingEdge: tailAt(tailTe, tip, arm),
    }),
  );
  const flaps = X_ARMS.map(
    (arm, i): Flap => ({
      id: `flap_${i + 1}`,
      wingId: `tail_${i + 1}`,
      actuatorId: `flap${i + 1}`,
      chordFraction: p.tail_flap_chord_fraction,
      rootLeadingEdge: tailAt(hinge, radius, arm),
      rootTrailingEdge: tailAt(tailTe, radius, arm),
      tipLeadingEdge: tailAt(hinge, tip, arm),
      tipTrailingEdge: tailAt(tailTe, tip, arm),
    }),
  );

  return {
    wings: [...wings, ...tail],
    slots: [
      // The propeller at the tip's leading edge, pulling along the nose.
      ...X_ARMS.map(
        (arm, i): MotorSlot => ({
          id: `motor_${i + 1}`,
          kind: "motor",
          actuatorId: `motor${i + 1}`,
          positionBody: tailAt(tailLe, tip, arm),
          thrustAxisBody: [1, 0, 0],
          spin: arm.spin,
        }),
      ),
      // A flap's servo at the middle of its hinge line.
      ...flaps.map(
        (f): FlapSlot => ({
          id: f.id,
          kind: "flap",
          actuatorId: f.actuatorId,
          flapId: f.id,
          positionBody: [
            (f.rootLeadingEdge[0] + f.tipLeadingEdge[0]) / 2,
            (f.rootLeadingEdge[1] + f.tipLeadingEdge[1]) / 2,
            (f.rootLeadingEdge[2] + f.tipLeadingEdge[2]) / 2,
          ],
        }),
      ),
    ],
    contacts: [
      ...tail.map((w): SkeletonContact => ({ kind: "gear", positionBody: w.tipTrailingEdge })),
      { kind: "structure", positionBody: [0, 0, 0] },
      ...tail.map((w): SkeletonContact => ({ kind: "structure", positionBody: w.tipLeadingEdge })),
      ...wings.flatMap((w): SkeletonContact[] => [
        { kind: "structure", positionBody: w.tipLeadingEdge },
        { kind: "structure", positionBody: w.tipTrailingEdge },
      ]),
    ],
    fuselage: { noseBody: [0, 0, 0], tailBody: [tailTe, 0, 0], diameterM: p.body_diameter_m },
    flaps,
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
  ["x-tail-tailsitter", template(xTailParams, expandXTailTailsitter)],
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
    const kind = aircraft.parts[mount.part]?.kind;
    if (mount.slot === undefined) {
      // The motor slot gives a rotor its thrust axis, spin and actuator, the flap slot a servo its
      // flap; a free mount has neither.
      if (kind === "propulsion" || kind === "servo") {
        const where = kind === "propulsion" ? "a motor slot" : "a flap slot";
        issues.push({
          path: `mounts[${i}].part`,
          message: `a part of kind ${kind} must be mounted in ${where}`,
        });
      }
      return;
    }
    const path = `mounts[${i}].slot`;
    const slot = skeleton.slots.find((s) => s.id === mount.slot);
    if (!slot) {
      issues.push({ path, message: `the skeleton has no slot "${mount.slot}"` });
    } else if (used.has(slot.id)) {
      issues.push({ path, message: `slot "${slot.id}" is already taken` });
    } else {
      used.add(slot.id);
      const takes = slot.kind === "motor" ? "propulsion" : "servo";
      if (kind !== takes) {
        issues.push({
          path: `mounts[${i}].part`,
          message: `slot "${slot.id}" takes a part of kind ${takes}`,
        });
      }
      if (slot.kind === "flap" && mount.deflection_deg === undefined) {
        issues.push({
          path: `mounts[${i}]`,
          message: `a servo in flap slot "${slot.id}" needs deflection_deg: [min, max]`,
        });
      }
    }
    if (mount.deflection_deg !== undefined && slot?.kind !== "flap") {
      issues.push({
        path: `mounts[${i}].deflection_deg`,
        message: "only for a servo in a flap slot",
      });
    }
  });
  if (issues.length > 0) throw new AircraftFileError(issues);
  return { aircraft, skeleton };
}
