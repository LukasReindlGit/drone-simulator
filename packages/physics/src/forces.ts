// Force sources. Each one turns the body state and the actuator commands into a force (NED, on the
// CG) and a moment (FRD, about the CG). The list is internal to `physics`
// (docs/07-architecture.md section 3); the aero source (#15) is in aero.ts.
import type { ContactPoint, Rotor, Vec3 } from "@drone-sim/design";
import { interpolate } from "./curve.js";
import { add, cross, type Quat, rotate, rotateInverse, scale, sub, ZERO3 } from "./math.js";

/**
 * Standard acceleration of gravity, m/s². Defined value: 3rd CGPM (1901); the same constant as
 * ArduPilot's GRAVITY_MSS.
 */
export const STANDARD_GRAVITY_MPS2 = 9.80665;

/**
 * Air density of the ISA at sea level, kg/m³ (ISO 2533:1975), the density the quick bake assumes
 * for its Reynolds numbers too.
 */
export const ISA_SEA_LEVEL_DENSITY_KG_M3 = 1.225;

/**
 * What the world is like during a step. The ground is the flat plane NED down = 0 (the level of
 * the spawn point's ground). The air is still (no wind yet).
 */
export interface Environment {
  gravityMps2: number;
  /** For the aerodynamic forces and the prop wash (#15), kg/m³. */
  airDensityKgPerM3: number;
}

export const STANDARD_ENVIRONMENT: Environment = {
  gravityMps2: STANDARD_GRAVITY_MPS2,
  airDensityKgPerM3: ISA_SEA_LEVEL_DENSITY_KG_M3,
};

/** The kinematic state the force sources see. Position and velocity are those of the CG. */
export interface BodyState {
  positionNed: Vec3;
  velocityNed: Vec3;
  attitudeNedFrd: Quat;
  angularRateFrd: Vec3;
}

export interface Wrench {
  /** Force on the CG in N, NED. */
  forceNed: Vec3;
  /** Moment about the CG in N·m, FRD. */
  momentFrd: Vec3;
}

export interface ForceSource {
  /** Named in a `PhysicsInvalidError` when this source produces a non-finite value. */
  readonly name: string;
  /**
   * `motorCommands` holds one command 0..1 per rotor of the model, in model order; `flapsRad` the
   * deflection of each flap of the model (#35), in model order, rad (missing: neutral).
   */
  wrench(
    state: BodyState,
    motorCommands: readonly number[],
    env: Environment,
    flapsRad?: readonly number[],
  ): Wrench;
}

/**
 * Gravity: F = m·g, straight down (NED +z), acting on the CG so it has no moment.
 * Newton's law of gravitation in its uniform-field form. Named approximation: flat Earth with
 * constant g, no variation with altitude or latitude (flights here span metres, not kilometres).
 */
export function gravity(massKg: number): ForceSource {
  return {
    name: "gravity",
    wrench: (_state, _cmd, env) => ({
      forceNed: [0, 0, massKg * env.gravityMps2],
      momentFrd: ZERO3,
    }),
  };
}

/**
 * Thrust of a propeller with air coming into its disc along the thrust axis at `axialMps` (the
 * aircraft moving along its thrust axis), from the static thrust T₀ measured at the same command.
 * Ideal actuator disc (momentum theory in axial flight; J. G. Leishman, Principles of Helicopter
 * Aerodynamics, 2nd ed. (2006), chapter 2): the induced velocity is vᵢ = -V/2 + √(V²/4 + T/(2ρA))
 * and the ideal power P = T·(V + vᵢ); in the static case P₀ = T₀·√(T₀/(2ρA)). Named approximation:
 * the motor delivers the same power at the same command whatever the inflow, so T solves
 * T·(V + vᵢ(T)) = P₀ (bisection, the left side grows with T). The thrust therefore falls as the
 * aircraft speeds up along its axis, which static test data cannot show. For V ≤ 0 (descending
 * into its own wake, vortex ring state) momentum theory does not hold and the static thrust is
 * kept, as before.
 */
export function thrustInAxialFlowN(
  staticThrustN: number,
  discAreaM2: number,
  densityKgPerM3: number,
  axialMps: number,
): number {
  if (!(staticThrustN > 0) || !(axialMps > 0)) return staticThrustN;
  const k = 1 / (2 * densityKgPerM3 * discAreaM2);
  const power = staticThrustN * Math.sqrt(staticThrustN * k);
  const vi = (t: number) => -axialMps / 2 + Math.sqrt((axialMps * axialMps) / 4 + t * k);
  let lo = 0;
  let hi = staticThrustN;
  for (let i = 0; i < 48; i++) {
    const mid = (lo + hi) / 2;
    if (mid * (axialMps + vi(mid)) > power) hi = mid;
    else lo = mid;
  }
  return (lo + hi) / 2;
}

/**
 * One motor with its propeller.
 * - Thrust T(c) and propeller torque Q(c) are read from the measured static curves.
 * - The thrust acts along the thrust axis at the rotor position: F = T·a, M = r × F with r from
 *   the CG (moment of a force about a point).
 * - The airframe feels the reaction to the motor torque, which in steady state equals the drag
 *   torque on the propeller (Newton's third law): M = -spin·Q·a.
 * - With air coming into the disc along the thrust axis (the aircraft flying forward on its
 *   motors, #36) the thrust falls from the static value as momentum theory says
 *   (`thrustInAxialFlowN`), with the axial speed of the rotor's own point, v_cg + ω × r. A rotor
 *   without a propeller diameter keeps the static thrust.
 * Named approximations: the torque stays the static one; flow across the disc (edgewise) is left
 * out; instant motor response (no spin-up lag); no gyroscopic moment of the spinning propeller.
 * The slipstream blown over the wings is the aero source's prop wash (aero.ts, #15), which still
 * uses the static thrust.
 */
export function rotorSource(rotor: Rotor, index: number, cgBody: Vec3): ForceSource {
  const arm = sub(rotor.positionBody, cgBody);
  const axis = rotor.thrustAxisBody;
  const radius = (rotor.propDiameterM ?? 0) / 2;
  const discAreaM2 = Math.PI * radius * radius;
  return {
    name: `rotor ${rotor.actuatorId}`,
    wrench: (state, motorCommands, env) => {
      const c = motorCommands[index] ?? 0;
      const staticN = interpolate(rotor.thrustCurveN, c);
      let thrustN = staticN;
      if (discAreaM2 > 0) {
        const v = add(
          rotateInverse(state.attitudeNedFrd, state.velocityNed),
          cross(state.angularRateFrd, arm),
        );
        const axial = v[0] * axis[0] + v[1] * axis[1] + v[2] * axis[2];
        thrustN = thrustInAxialFlowN(staticN, discAreaM2, env.airDensityKgPerM3, axial);
      }
      const torqueNm = interpolate(rotor.torqueCurveNm, c);
      const forceFrd = scale(axis, thrustN);
      const reaction = scale(axis, -rotor.spin * torqueNm);
      return {
        forceNed: rotate(state.attitudeNedFrd, forceFrd),
        momentFrd: add(cross(arm, forceFrd), reaction),
      };
    },
  };
}

/**
 * Below this tangential speed friction is ramped down linearly to zero instead of switching
 * direction, so a body at rest does not chatter. Named approximation (regularized Coulomb
 * friction, the approach of penalty-based simulators such as Drake's "stiction tolerance"): a
 * body on a slope or pushed sideways creeps at up to this speed instead of sticking. The value
 * keeps friction stable for steps up to 1/400 s with friction coefficients up to 1.
 */
export const STICTION_TOLERANCE_MPS = 0.01;

/**
 * Ground contact at one point, against the plane NED down = 0.
 * - Normal force: linear spring-damper (Kelvin-Voigt) on the penetration depth d and its rate,
 *   N = k·d + c·ḋ, clamped at zero so the ground never pulls. Source: Gilardi and Sharf,
 *   "Literature survey of contact dynamics modelling", Mechanism and Machine Theory 37 (2002)
 *   1213-1239, section on the Kelvin-Voigt model, which also names the tension it would otherwise
 *   produce on separation.
 * - Friction: Coulomb, |F_t| = μ·N against the tangential velocity of the point, regularized
 *   below `STICTION_TOLERANCE_MPS`.
 * The point's velocity is v_cg + R·(ω × r) (rigid-body velocity field).
 */
export function contactSource(contact: ContactPoint, index: number, cgBody: Vec3): ForceSource {
  const arm = sub(contact.positionBody, cgBody);
  const k = contact.stiffnessNPerM;
  const c = contact.dampingNsPerM;
  const mu = contact.frictionCoefficient;
  return {
    name: `contact ${index} (${contact.kind})`,
    wrench: (state) => {
      const q = state.attitudeNedFrd;
      const armNed = rotate(q, arm);
      const depth = state.positionNed[2] + armNed[2];
      if (depth <= 0) return { forceNed: ZERO3, momentFrd: ZERO3 };
      const pointVelocity = add(state.velocityNed, rotate(q, cross(state.angularRateFrd, arm)));
      const normalN = k * depth + c * pointVelocity[2];
      if (normalN <= 0) return { forceNed: ZERO3, momentFrd: ZERO3 };
      const vx = pointVelocity[0];
      const vy = pointVelocity[1];
      const speed = Math.sqrt(vx * vx + vy * vy);
      const frictionPerSpeed = (mu * normalN) / Math.max(speed, STICTION_TOLERANCE_MPS);
      const forceNed: Vec3 = [-frictionPerSpeed * vx, -frictionPerSpeed * vy, -normalN];
      return { forceNed, momentFrd: cross(arm, rotateInverse(q, forceNed)) };
    },
  };
}
