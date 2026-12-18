// The rigid body: a 6-DoF body under the force sources, integrated with classical RK4.
// Deterministic: no I/O, no wall clock, no randomness. The same calls give bit-identical states.
import type { ActuatorId, AeroModel, Mat3, SimModel, Vec3, WashedArea } from "@drone-sim/design";
import { aeroSource } from "./aero.js";
import { commandedDeflectionRad, flapSource, servoStep } from "./flap.js";
import { type BatteryState, batteryState, checkBattery, drain } from "./battery.js";
import { checkCurve, interpolate } from "./curve.js";
import {
  type BodyState,
  contactSource,
  type Environment,
  type ForceSource,
  gravity,
  rotorSource,
} from "./forces.js";
import {
  add,
  cross,
  determinant,
  IDENTITY_QUAT,
  invert,
  mulMatVec,
  norm,
  type Quat,
  quatMul,
  quatNormalize,
  scale,
  sub,
  ZERO3,
} from "./math.js";

/** Actuator commands for one physics step: motors 0..1, servos -1..1. */
export type ActuatorCommands = Readonly<Record<ActuatorId, number>>;

/** The true state of the aircraft after a step. Position, velocity, acceleration: of the CG. */
export interface TruthState {
  /** Simulation time in s. */
  timeS: number;
  /** m, NED, from the world origin (on the ground below the spawn point). */
  positionNed: Vec3;
  /** m/s, NED. */
  velocityNed: Vec3;
  /** m/s², NED: the kinematic acceleration, gravity included (zero at rest). */
  accelerationNed: Vec3;
  /** Rotates FRD body vectors into NED. Scalar first, [w, x, y, z]. */
  attitudeNedFrd: Quat;
  /** rad/s, FRD. */
  angularRateFrd: Vec3;
  battery: BatteryState;
  /**
   * Deflection of each flap of the model (#35), in model order, rad: where its servo has moved
   * it. Left out by producers that have no flaps to report.
   */
  flapDeflectionsRad?: readonly number[];
}

/** Where a run starts. Missing fields: at the origin, level, at rest, battery full, time 0. */
export interface InitialState {
  timeS?: number;
  positionNed?: Vec3;
  velocityNed?: Vec3;
  attitudeNedFrd?: Quat;
  angularRateFrd?: Vec3;
  stateOfCharge?: number;
}

/** The physics contract (docs/07-architecture.md section 3). */
export interface Physics {
  /** Starts over from `initial` and returns the state there (motors off). */
  reset(initial: InitialState, env: Environment): TruthState;
  /** Advances by `dtS` with the commands held over the step and returns the new state. */
  step(dtS: number, cmd: ActuatorCommands, env: Environment): TruthState;
}

/** A force source or the state went non-finite. The session turns this into `physics_invalid`. */
export class PhysicsInvalidError extends Error {
  constructor(
    message: string,
    /** The force source that produced the bad value, if one did. */
    readonly source?: string,
  ) {
    super(message);
    this.name = "PhysicsInvalidError";
  }
}

interface Derivative {
  velocityNed: Vec3;
  accelerationNed: Vec3;
  attitudeRate: Quat;
  angularAccelerationFrd: Vec3;
}

export class RigidBodyPhysics implements Physics {
  private readonly sources: readonly ForceSource[];
  private readonly inertia: Mat3;
  private readonly inverseInertia: Mat3;
  private body: BodyState | undefined;
  private timeS = 0;
  private stateOfCharge = 1;
  /** Where the servos have moved the flaps, rad, in model order; held over a step. */
  private flapsRad: number[];

  constructor(private readonly model: SimModel) {
    checkSimModel(model);
    this.inertia = model.inertiaBody;
    this.inverseInertia = invert(model.inertiaBody);
    this.sources = [
      gravity(model.massKg),
      ...model.rotors.map((r, i) => rotorSource(r, i, model.cgBody)),
      ...model.contacts.map((c, i) => contactSource(c, i, model.cgBody)),
      ...(model.aero === undefined ? [] : [aeroSource(model.aero, model.rotors, model.cgBody)]),
      ...(model.flaps === undefined || model.flaps.length === 0
        ? []
        : [flapSource(model.flaps, model.rotors, model.cgBody)]),
    ];
    this.flapsRad = (model.flaps ?? []).map(() => 0);
  }

  reset(initial: InitialState, env: Environment): TruthState {
    const soc = initial.stateOfCharge ?? 1;
    if (!(soc >= 0 && soc <= 1)) throw new RangeError("stateOfCharge must be within 0..1");
    const body: BodyState = {
      positionNed: initial.positionNed ?? ZERO3,
      velocityNed: initial.velocityNed ?? ZERO3,
      attitudeNedFrd: quatNormalize(initial.attitudeNedFrd ?? IDENTITY_QUAT),
      angularRateFrd: initial.angularRateFrd ?? ZERO3,
    };
    checkFiniteBody(body);
    this.body = body;
    this.timeS = initial.timeS ?? 0;
    this.stateOfCharge = soc;
    // Flaps start at neutral.
    this.flapsRad = (this.model.flaps ?? []).map(() => 0);
    const off = this.model.rotors.map(() => 0);
    return this.truth(body, off, env, 0);
  }

  step(dtS: number, cmd: ActuatorCommands, env: Environment): TruthState {
    const s0 = this.body;
    if (s0 === undefined) throw new Error("reset() before step()");
    if (!(dtS > 0 && Number.isFinite(dtS))) throw new RangeError("dtS must be positive and finite");
    const motors = this.motorCommands(cmd);
    // The servos move first; the flaps then hold their new deflection over the step (named
    // approximation: a zero-order hold, as for the commands, at most one step's travel early).
    this.flapsRad = this.moveFlaps(cmd, dtS);
    const currentA = this.model.rotors.reduce(
      (sum, r, i) => sum + interpolate(r.currentCurveA, motors[i] ?? 0),
      0,
    );

    // Classical fourth-order Runge-Kutta (Kutta 1901), with the commands held over the step.
    const k1 = this.derivative(s0, motors, env);
    const k2 = this.derivative(advance(s0, k1, dtS / 2), motors, env);
    const k3 = this.derivative(advance(s0, k2, dtS / 2), motors, env);
    const k4 = this.derivative(advance(s0, k3, dtS), motors, env);
    const s1 = advance(s0, combine(k1, k2, k3, k4), dtS);
    // Named approximation: RK4 does not keep |q| = 1 exactly; project back onto unit length.
    const body: BodyState = { ...s1, attitudeNedFrd: quatNormalize(s1.attitudeNedFrd) };
    checkFiniteBody(body);

    this.body = body;
    this.timeS += dtS;
    this.stateOfCharge = drain(this.model.battery, this.stateOfCharge, currentA, dtS);
    return this.truth(body, motors, env, currentA);
  }

  /**
   * Each flap's servo over one step towards its commanded deflection (`commandedDeflectionRad`,
   * `servoStep`). A missing command is neutral. Named approximation: the servos draw no current
   * from the battery and keep working when it is empty (a receiver's own supply).
   */
  private moveFlaps(cmd: ActuatorCommands, dtS: number): number[] {
    return (this.model.flaps ?? []).map((f, i) => {
      const c = cmd[f.actuatorId] ?? 0;
      if (!Number.isFinite(c)) throw new RangeError(`command ${f.actuatorId} is not finite`);
      return servoStep(this.flapsRad[i] ?? 0, commandedDeflectionRad(c, f), f.rateRadPerS, dtS);
    });
  }

  /** One command 0..1 per rotor. A missing command is 0; an empty battery stops every motor. */
  private motorCommands(cmd: ActuatorCommands): number[] {
    const powered = this.stateOfCharge > 0;
    return this.model.rotors.map((r) => {
      const c = cmd[r.actuatorId] ?? 0;
      if (!Number.isFinite(c)) throw new RangeError(`command ${r.actuatorId} is not finite`);
      return powered ? Math.min(1, Math.max(0, c)) : 0;
    });
  }

  private truth(
    body: BodyState,
    motors: readonly number[],
    env: Environment,
    currentA: number,
  ): TruthState {
    return {
      timeS: this.timeS,
      positionNed: body.positionNed,
      velocityNed: body.velocityNed,
      accelerationNed: this.derivative(body, motors, env).accelerationNed,
      attitudeNedFrd: body.attitudeNedFrd,
      angularRateFrd: body.angularRateFrd,
      battery: batteryState(this.model.battery, this.stateOfCharge, currentA),
      flapDeflectionsRad: [...this.flapsRad],
    };
  }

  /**
   * Equations of motion of a rigid body (e.g. Stevens, Lewis, Johnson, "Aircraft Control and
   * Simulation", 3rd ed., chapter 1):
   * - Newton: dv/dt = ΣF / m (NED, an inertial frame under the flat-Earth approximation)
   * - Euler: dω/dt = I⁻¹ (ΣM - ω × I·ω) (FRD, about the CG)
   * - Quaternion kinematics: dq/dt = ½ q ⊗ (0, ω), ω in the body frame.
   */
  private derivative(s: BodyState, motors: readonly number[], env: Environment): Derivative {
    let force: Vec3 = ZERO3;
    let moment: Vec3 = ZERO3;
    for (const source of this.sources) {
      const w = source.wrench(s, motors, env, this.flapsRad);
      if (!isFiniteVec(w.forceNed) || !isFiniteVec(w.momentFrd)) {
        throw new PhysicsInvalidError(`${source.name} produced a non-finite value`, source.name);
      }
      force = add(force, w.forceNed);
      moment = add(moment, w.momentFrd);
    }
    const w = s.angularRateFrd;
    const q = quatMul(s.attitudeNedFrd, [0, w[0], w[1], w[2]]);
    return {
      velocityNed: s.velocityNed,
      accelerationNed: scale(force, 1 / this.model.massKg),
      attitudeRate: [q[0] / 2, q[1] / 2, q[2] / 2, q[3] / 2],
      angularAccelerationFrd: mulMatVec(
        this.inverseInertia,
        sub(moment, cross(w, mulMatVec(this.inertia, w))),
      ),
    };
  }
}

function advance(s: BodyState, d: Derivative, h: number): BodyState {
  const q = s.attitudeNedFrd;
  const r = d.attitudeRate;
  return {
    positionNed: add(s.positionNed, scale(d.velocityNed, h)),
    velocityNed: add(s.velocityNed, scale(d.accelerationNed, h)),
    attitudeNedFrd: [q[0] + r[0] * h, q[1] + r[1] * h, q[2] + r[2] * h, q[3] + r[3] * h],
    angularRateFrd: add(s.angularRateFrd, scale(d.angularAccelerationFrd, h)),
  };
}

/** The RK4 weighted mean (k1 + 2·k2 + 2·k3 + k4) / 6. */
function combine(k1: Derivative, k2: Derivative, k3: Derivative, k4: Derivative): Derivative {
  const v = (a: Vec3, b: Vec3, c: Vec3, d: Vec3): Vec3 =>
    scale(add(add(a, scale(add(b, c), 2)), d), 1 / 6);
  const q = (a: Quat, b: Quat, c: Quat, d: Quat): Quat => [
    (a[0] + 2 * (b[0] + c[0]) + d[0]) / 6,
    (a[1] + 2 * (b[1] + c[1]) + d[1]) / 6,
    (a[2] + 2 * (b[2] + c[2]) + d[2]) / 6,
    (a[3] + 2 * (b[3] + c[3]) + d[3]) / 6,
  ];
  return {
    velocityNed: v(k1.velocityNed, k2.velocityNed, k3.velocityNed, k4.velocityNed),
    accelerationNed: v(
      k1.accelerationNed,
      k2.accelerationNed,
      k3.accelerationNed,
      k4.accelerationNed,
    ),
    attitudeRate: q(k1.attitudeRate, k2.attitudeRate, k3.attitudeRate, k4.attitudeRate),
    angularAccelerationFrd: v(
      k1.angularAccelerationFrd,
      k2.angularAccelerationFrd,
      k3.angularAccelerationFrd,
      k4.angularAccelerationFrd,
    ),
  };
}

function isFiniteVec(v: readonly number[]): boolean {
  return v.every(Number.isFinite);
}

function checkFiniteBody(s: BodyState): void {
  for (const [key, value] of Object.entries(s) as [string, readonly number[]][]) {
    if (!isFiniteVec(value)) throw new PhysicsInvalidError(`state ${key} is not finite`);
  }
}

const UNIT_TOLERANCE = 1e-9;

/** Rejects a SimModel the physics cannot fly, with the path of the first bad value. */
export function checkSimModel(m: SimModel): void {
  if (!(m.massKg > 0 && Number.isFinite(m.massKg))) {
    throw new RangeError("massKg: must be positive and finite");
  }
  if (!isFiniteVec(m.cgBody)) throw new RangeError("cgBody: not finite");
  checkInertia(m.inertiaBody);
  m.rotors.forEach((r, i) => {
    const path = `rotors[${i}]`;
    if (!isFiniteVec(r.positionBody)) throw new RangeError(`${path}.positionBody: not finite`);
    if (!(Math.abs(norm(r.thrustAxisBody) - 1) <= UNIT_TOLERANCE)) {
      throw new RangeError(`${path}.thrustAxisBody: must be a unit vector`);
    }
    if (r.spin !== 1 && r.spin !== -1) throw new RangeError(`${path}.spin: must be 1 or -1`);
    checkCurve(r.thrustCurveN, `${path}.thrustCurveN`);
    checkCurve(r.torqueCurveNm, `${path}.torqueCurveNm`);
    checkCurve(r.currentCurveA, `${path}.currentCurveA`);
  });
  m.contacts.forEach((c, i) => {
    const path = `contacts[${i}]`;
    if (!isFiniteVec(c.positionBody)) throw new RangeError(`${path}.positionBody: not finite`);
    if (!(c.stiffnessNPerM > 0 && Number.isFinite(c.stiffnessNPerM))) {
      throw new RangeError(`${path}.stiffnessNPerM: must be positive and finite`);
    }
    if (!(c.dampingNsPerM >= 0 && Number.isFinite(c.dampingNsPerM))) {
      throw new RangeError(`${path}.dampingNsPerM: must not be negative`);
    }
    if (!(c.frictionCoefficient >= 0 && Number.isFinite(c.frictionCoefficient))) {
      throw new RangeError(`${path}.frictionCoefficient: must not be negative`);
    }
  });
  checkBattery(m.battery, "battery");
  if (m.aero !== undefined) checkAero(m.aero, m.rotors.length, (i) => m.rotors[i]?.propDiameterM);
  const propDiameter = (i: number) => m.rotors[i]?.propDiameterM;
  const ids = new Set(m.rotors.map((r) => r.actuatorId));
  (m.flaps ?? []).forEach((f, i) => {
    const path = `flaps[${i}]`;
    if (ids.has(f.actuatorId)) throw new RangeError(`${path}.actuatorId: used twice`);
    ids.add(f.actuatorId);
    for (const key of ["hingeAxisBody", "chordAxisBody"] as const) {
      if (!(Math.abs(norm(f[key]) - 1) <= UNIT_TOLERANCE)) {
        throw new RangeError(`${path}.${key}: must be a unit vector`);
      }
    }
    if (norm(cross(f.hingeAxisBody, f.chordAxisBody)) < 1e-6) {
      throw new RangeError(`${path}.chordAxisBody: must not lie along the hinge`);
    }
    if (!isFiniteVec(f.forcePointBody)) throw new RangeError(`${path}.forcePointBody: not finite`);
    for (const key of ["panelAreaM2", "panelChordM", "aspectRatio", "rateRadPerS"] as const) {
      if (!(f[key] > 0 && Number.isFinite(f[key]))) {
        throw new RangeError(`${path}.${key}: must be positive and finite`);
      }
    }
    if (!(f.chordFraction > 0 && f.chordFraction <= 1)) {
      throw new RangeError(`${path}.chordFraction: must be within 0..1`);
    }
    if (!(f.minDeflectionRad < 0 && f.minDeflectionRad > -Math.PI / 2)) {
      throw new RangeError(`${path}.minDeflectionRad: must be within -90°..0`);
    }
    if (!(f.maxDeflectionRad > 0 && f.maxDeflectionRad < Math.PI / 2)) {
      throw new RangeError(`${path}.maxDeflectionRad: must be within 0..90°`);
    }
    checkWashed(f.washed, f.panelAreaM2, m.rotors.length, propDiameter, `${path}.washed`);
  });
}

/** Washed areas that belong to rotors with a propeller, each within the area they are part of. */
function checkWashed(
  washed: readonly WashedArea[],
  totalAreaM2: number,
  rotorCount: number,
  propDiameter: (rotor: number) => number | undefined,
  prefix: string,
): void {
  washed.forEach((w, i) => {
    const path = `${prefix}[${i}]`;
    if (!(Number.isInteger(w.rotor) && w.rotor >= 0 && w.rotor < rotorCount)) {
      throw new RangeError(`${path}.rotor: no such rotor`);
    }
    const d = propDiameter(w.rotor);
    if (!(d !== undefined && d > 0 && Number.isFinite(d))) {
      throw new RangeError(`${path}.rotor: the rotor has no propeller diameter`);
    }
    if (!(w.areaM2 > 0 && w.areaM2 <= totalAreaM2)) {
      throw new RangeError(`${path}.areaM2: must be positive and at most the panel area`);
    }
    if (!isFiniteVec(w.centroidBody)) throw new RangeError(`${path}.centroidBody: not finite`);
    if (!(w.distanceM >= 0 && Number.isFinite(w.distanceM))) {
      throw new RangeError(`${path}.distanceM: must not be negative`);
    }
    if (!(w.velocityRatio >= 1 && w.velocityRatio <= 2)) {
      throw new RangeError(`${path}.velocityRatio: must be within 1..2`);
    }
  });
}

/** Strictly ascending finite numbers, at least one. */
function checkAxis(axis: readonly number[], path: string): void {
  if (axis.length === 0) throw new RangeError(`${path}: empty`);
  axis.forEach((x, i) => {
    if (!Number.isFinite(x)) throw new RangeError(`${path}[${i}]: not finite`);
    const prev = axis[i - 1];
    if (prev !== undefined && !(x > prev)) {
      throw new RangeError(`${path}[${i}]: must be strictly ascending`);
    }
  });
}

/**
 * The aero model: tables whose shape matches their grid, with every direction of the flow covered
 * (α from -180 to 180°, β from -90 to 90°) and positive airspeeds; positive reference values; and
 * washed areas that belong to rotors with a propeller.
 */
function checkAero(
  a: AeroModel,
  rotorCount: number,
  propDiameter: (rotor: number) => number | undefined,
): void {
  const t = a.tables;
  const g = t.grid;
  checkAxis(g.alphaDeg, "aero.tables.grid.alphaDeg");
  checkAxis(g.betaDeg, "aero.tables.grid.betaDeg");
  checkAxis(g.airspeedMps, "aero.tables.grid.airspeedMps");
  if (g.alphaDeg[0] !== -180 || g.alphaDeg[g.alphaDeg.length - 1] !== 180) {
    throw new RangeError("aero.tables.grid.alphaDeg: must run from -180 to 180");
  }
  if (g.betaDeg[0] !== -90 || g.betaDeg[g.betaDeg.length - 1] !== 90) {
    throw new RangeError("aero.tables.grid.betaDeg: must run from -90 to 90");
  }
  if (!((g.airspeedMps[0] ?? 0) > 0)) {
    throw new RangeError("aero.tables.grid.airspeedMps: must be positive");
  }
  for (const name of ["CL", "CD", "CY", "Cl", "Cm", "Cn"] as const) {
    const path = `aero.tables.coefficients.${name}`;
    const table = t.coefficients[name];
    if (table?.length !== g.airspeedMps.length) throw new RangeError(`${path}: shape`);
    for (const plane of table) {
      if (plane.length !== g.betaDeg.length) throw new RangeError(`${path}: shape`);
      for (const row of plane) {
        if (row.length !== g.alphaDeg.length) throw new RangeError(`${path}: shape`);
        if (!isFiniteVec(row)) throw new RangeError(`${path}: not finite`);
      }
    }
  }
  const r = t.reference;
  if (!isFiniteVec(r.pointBody))
    throw new RangeError("aero.tables.reference.pointBody: not finite");
  for (const key of ["areaM2", "chordM", "spanM"] as const) {
    if (!(r[key] > 0 && Number.isFinite(r[key]))) {
      throw new RangeError(`aero.tables.reference.${key}: must be positive and finite`);
    }
  }
  if (!(a.panelAreaM2 > 0 && Number.isFinite(a.panelAreaM2))) {
    throw new RangeError("aero.panelAreaM2: must be positive and finite");
  }
  checkWashed(a.washed, a.panelAreaM2, rotorCount, propDiameter, "aero.washed");
}

/** Symmetric and positive definite (Sylvester's criterion: all leading principal minors > 0). */
function checkInertia(i: Mat3): void {
  if (!i.every(isFiniteVec)) throw new RangeError("inertiaBody: not finite");
  const scaleOf = Math.max(...i.map((row) => Math.max(...row.map(Math.abs))));
  const tol = 1e-12 * scaleOf;
  if (
    Math.abs(i[0][1] - i[1][0]) > tol ||
    Math.abs(i[0][2] - i[2][0]) > tol ||
    Math.abs(i[1][2] - i[2][1]) > tol
  ) {
    throw new RangeError("inertiaBody: must be symmetric");
  }
  const minor2 = i[0][0] * i[1][1] - i[0][1] * i[1][0];
  if (!(i[0][0] > 0 && minor2 > 0 && determinant(i) > 0)) {
    throw new RangeError("inertiaBody: must be positive definite");
  }
}
