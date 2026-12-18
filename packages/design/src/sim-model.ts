// The SimModel: what `design` compiles from an aircraft and the only thing `physics` knows about
// it. Flat and numeric. SI units; body frame FRD with the origin at the design datum (the nose
// point of the skeleton). Contract: docs/07-architecture.md section 3.
import type { AeroTables } from "./aero-tables.js";

/** A 3-vector in SI units. The frame (NED or FRD) is named by the field that holds it. */
export type Vec3 = readonly [number, number, number];

/** A 3x3 matrix as three rows. */
export type Mat3 = readonly [Vec3, Vec3, Vec3];

/** Names one actuator of the aircraft, e.g. "motor1" or "flap1". */
export type ActuatorId = string;

/**
 * A measured curve as [x, y] points with strictly ascending x. Read by linear interpolation
 * between points and held constant outside the first and last point.
 */
export type Curve = readonly (readonly [number, number])[];

/** One motor with its propeller. */
export interface Rotor {
  /** The actuator command (0..1) that drives this motor. */
  actuatorId: ActuatorId;
  /** Where the thrust acts, m, FRD from the design datum. */
  positionBody: Vec3;
  /** Unit vector, FRD: the direction in which the thrust pushes the airframe. */
  thrustAxisBody: Vec3;
  /**
   * Sense of the propeller's rotation about `thrustAxisBody`: +1 is right-handed about the axis,
   * -1 left-handed. The airframe feels the drag torque on the propeller in the same sense, i.e.
   * the reaction torque is `-spin * torque * thrustAxisBody`.
   */
  spin: 1 | -1;
  /** Static thrust in N over the command 0..1, from a test-stand measurement. */
  thrustCurveN: Curve;
  /** Propeller drag torque in N·m over the command 0..1, from the same measurement. */
  torqueCurveNm: Curve;
  /** Electrical current in A drawn from the battery over the command 0..1. */
  currentCurveA: Curve;
  /**
   * Propeller diameter in m (the part's own). The disc area of the prop wash (#15) and the size the
   * browser draws. Without it the rotor blows no wash over the wings.
   */
  propDiameterM?: number;
}

/** Where the aircraft can touch the ground. */
export interface ContactPoint {
  /** `gear` is meant to touch the ground, `structure` is not (a crash). */
  kind: "gear" | "structure";
  /** m, FRD from the design datum. */
  positionBody: Vec3;
  /** Normal spring stiffness in N/m. */
  stiffnessNPerM: number;
  /** Normal damping in N·s/m. */
  dampingNsPerM: number;
  /** Coulomb friction coefficient against the ground, dimensionless. */
  frictionCoefficient: number;
}

/** A battery as an open-circuit voltage behind an internal resistance. */
export interface BatteryModel {
  capacityAh: number;
  /** Open-circuit voltage of the whole pack in V over the state of charge 0..1. */
  openCircuitVoltageV: Curve;
  /** Internal resistance of the whole pack in Ω. */
  internalResistanceOhm: number;
}

/**
 * The part of the wing panels that lies in one propeller's slipstream (prop-wash.ts), worked out
 * once from the skeleton for the slipstream of a static (hovering) propeller.
 */
export interface WashedArea {
  /** Index of the rotor in `SimModel.rotors`. */
  rotor: number;
  /** Planform area of the wing panels inside the slipstream, m². */
  areaM2: number;
  /** Centroid of that area, m, FRD from the design datum: where its force acts. */
  centroidBody: Vec3;
  /** Its mean distance behind the propeller disc along the thrust axis, m. */
  distanceM: number;
  /** Slipstream velocity there over the induced velocity at the disc, w(x)/vᵢ: 1 at the disc, 2 far behind. */
  velocityRatio: number;
}

/** Aerodynamics: the baked tables and what the prop wash needs (#15). */
export interface AeroModel {
  tables: AeroTables;
  /** Planform area of all wing panels, m²: the area the tables' forces are spread over for the wash. */
  panelAreaM2: number;
  washed: readonly WashedArea[];
}

/**
 * A movable flap on the trailing edge of a wing panel, driven by a servo (#35). Geometry is that
 * of the whole panel the flap belongs to: the flap changes the lift of the panel's section
 * (thin-airfoil theory, physics/src/flap.ts). Positive deflection is right-handed about the hinge
 * axis, from the panel's root to its tip.
 */
export interface FlapActuator {
  /** The actuator command (-1..1) that drives this flap's servo; 0 is neutral. */
  actuatorId: ActuatorId;
  /** Unit vector along the hinge line, from root to tip, FRD. */
  hingeAxisBody: Vec3;
  /** Unit vector along the panel's chord, from leading to trailing edge, FRD. */
  chordAxisBody: Vec3;
  /**
   * Where the force acts: the panel's quarter-chord point at its area centroid's span station,
   * m, FRD from the design datum.
   */
  forcePointBody: Vec3;
  /** Planform area of the whole panel (not only the flap), m². */
  panelAreaM2: number;
  /** Mean chord of the panel, area over span, m. */
  panelChordM: number;
  /**
   * Effective aspect ratio of the panel. For a panel on a fuselage the body is taken as a
   * reflection plane, so it is that of the panel and its mirror image: 2·b²/S.
   */
  aspectRatio: number;
  /** Flap chord over panel chord, 0..1. */
  chordFraction: number;
  /** Deflection at command -1 (negative) and +1 (positive), rad. */
  minDeflectionRad: number;
  maxDeflectionRad: number;
  /** The servo's speed, rad/s: how fast the flap follows its command. */
  rateRadPerS: number;
  /**
   * The part of the panel's area in each rotor's slipstream (prop-wash.ts), like `AeroModel.washed`
   * for this panel alone. Empty when no propeller blows over it.
   */
  washed: readonly WashedArea[];
}

/** design → physics. Physics knows nothing else about an aircraft. */
export interface SimModel {
  massKg: number;
  /** Centre of gravity, m, FRD from the design datum. */
  cgBody: Vec3;
  /** Inertia tensor in kg·m² about the CG, FRD axes. Symmetric, positive definite. */
  inertiaBody: Mat3;
  rotors: readonly Rotor[];
  contacts: readonly ContactPoint[];
  battery: BatteryModel;
  /** Left out when no aero bake is given: then the airframe feels no aerodynamic force. */
  aero?: AeroModel;
  /** Flaps with a servo (#35). Left out, or empty, for an aircraft without movable flaps. */
  flaps?: readonly FlapActuator[];
}
