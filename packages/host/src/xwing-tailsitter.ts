// A hardcoded SimModel of a small X-wing tailsitter, flown by the first headless closed-loop hover
// (#6) with the firmware's default motor model and rate gains. Since #27 the hover flies the
// compiled example aircraft instead, and this model is the firmware profile's reference airframe
// (REFERENCE_AIRFRAME in firmware-ardupilot): the profile scales its parameters from it. The
// numbers are illustrative values of plausible size for a 0.52 m, 0.7 kg foam X-wing with four 5"
// propellers on 4S, not measurements; each one says where it comes from.
import type { BatteryModel, ContactPoint, Curve, Rotor, SimModel, Vec3 } from "@drone-sim/design";
import { type InitialState, quatFromAxisAngle } from "@drone-sim/physics";

/** Samples f at n + 1 evenly spaced commands 0..1. */
function sampled(f: (c: number) => number, n = 10): Curve {
  return Array.from({ length: n + 1 }, (_, i): [number, number] => [i / n, f(i / n)]);
}

/**
 * Static thrust of one motor at full command (PWM 2000 µs), N: thrust-to-weight 2.9. ArduPilot
 * never commands more than Q_M_SPIN_MAX = 0.95, where the curve gives 4.6 N (2.7).
 */
const MAX_THRUST_N = 5;
/**
 * Shape of the thrust curve: T/Tmax = (1 - e)·c + e·c² with e = 0.65, the shape of ArduPilot's
 * thrust model (MOT_THST_EXPO default, AP_Motors_Thrust_Linearization.cpp), but over the whole
 * command 0..1. ArduPilot assumes that shape between SPIN_MIN and SPIN_MAX instead, so its
 * linearisation is close, not exact: a named approximation of these illustrative motors, which
 * the closed loop and the hover throttle computed through ArduPilot's own model absorb.
 */
const THRUST_EXPO = 0.65;
const thrust = (c: number) => MAX_THRUST_N * ((1 - THRUST_EXPO) * c + THRUST_EXPO * c * c);
/**
 * Propeller torque proportional to thrust, Q = k·T. For a fixed-pitch propeller both scale with
 * the square of the speed (static thrust and torque coefficients, e.g. McCormick, "Aerodynamics,
 * Aeronautics and Flight Mechanics", chapter 6), so their ratio is constant. k = 0.016 m: an
 * illustrative value of 5" propellers' order of magnitude.
 */
const TORQUE_PER_THRUST_M = 0.016;
/**
 * Current from momentum theory: ideal power T^1.5 / sqrt(2·ρ·A) (Leishman, "Principles of
 * Helicopter Aerodynamics", chapter 2), divided by an assumed figure of merit 0.6 and motor plus
 * ESC efficiency 0.75, at the 4S nominal voltage 14.8 V. 5" propeller: A = π·0.0635² m².
 */
const AIR_DENSITY = 1.225;
const DISC_AREA_M2 = Math.PI * 0.0635 ** 2;
const current = (c: number) =>
  thrust(c) ** 1.5 / Math.sqrt(2 * AIR_DENSITY * DISC_AREA_M2) / (0.6 * 0.75) / 14.8;

const THRUST_CURVE_N = sampled(thrust);
const TORQUE_CURVE_NM = sampled((c) => TORQUE_PER_THRUST_M * thrust(c));
const CURRENT_CURVE_A = sampled(current);

const NOSE: Vec3 = [1, 0, 0];

function rotor(actuatorId: string, positionBody: Vec3, spin: 1 | -1): Rotor {
  return {
    actuatorId,
    positionBody,
    thrustAxisBody: NOSE,
    spin,
    thrustCurveN: THRUST_CURVE_N,
    torqueCurveNm: TORQUE_CURVE_NM,
    currentCurveA: CURRENT_CURVE_A,
  };
}

function contact(kind: ContactPoint["kind"], positionBody: Vec3): ContactPoint {
  // Stiffness and damping: a stiff foam wingtip; 0.7 kg on four points sinks under 1 mm.
  return { kind, positionBody, stiffnessNPerM: 2000, dampingNsPerM: 30, frictionCoefficient: 0.5 };
}

/** 4S 1500 mAh LiPo: 3.3..4.2 V per cell, 0.01 Ω per cell. */
const BATTERY: BatteryModel = {
  capacityAh: 1.5,
  openCircuitVoltageV: [
    [0, 13.2],
    [0.1, 14.4],
    [0.9, 16.2],
    [1, 16.8],
  ],
  internalResistanceOhm: 0.04,
};

/** Motors 0.16 m from the centreline, on the wings at ±45°. */
const MOTOR_OFFSET = 0.16 * Math.SQRT1_2;
/** Wingtips: half span 0.26 m at ±45°. */
const TIP_OFFSET = 0.26 * Math.SQRT1_2;

/**
 * X-wing tailsitter, body frame FRD in cruise, datum at the nose. Wings in an X (seen from the
 * front, at ±45°), a motor on each wing, all thrusting forward (up in hover). Numbering and spin
 * follow ArduPilot's quad X in the tailsitter's copter frame (see `checkQuadXTailsitter` in
 * firmware-ardupilot): copter front = body +z (the belly), copter right = body +y.
 * It stands on the four wingtips' trailing edges (gear); the nose and the wingtips' leading edges
 * must never touch the ground (structure).
 */
export const XWING_TAILSITTER: SimModel = {
  massKg: 0.7,
  // Everything lies behind the nose datum, so x is negative. CG 0.1 m behind the nose.
  cgBody: [-0.1, 0, 0],
  // A cross of two 0.15 kg, 0.52 m wings (thin rods, m·L²/12 each) and four 32 g motors at
  // 0.16 m give Ixx ≈ 0.011; the other two axes see about half of that span.
  inertiaBody: [
    [0.011, 0, 0],
    [0, 0.0075, 0],
    [0, 0, 0.0075],
  ],
  // Motors 0.03 m behind the nose, ahead of the wings' leading edges.
  rotors: [
    rotor("motor1", [-0.03, MOTOR_OFFSET, MOTOR_OFFSET], 1),
    rotor("motor2", [-0.03, -MOTOR_OFFSET, -MOTOR_OFFSET], 1),
    rotor("motor3", [-0.03, -MOTOR_OFFSET, MOTOR_OFFSET], -1),
    rotor("motor4", [-0.03, MOTOR_OFFSET, -MOTOR_OFFSET], -1),
  ],
  // Wing chord 0.12 m: leading edge 0.08 m, trailing edge 0.2 m behind the nose.
  contacts: [
    contact("gear", [-0.2, TIP_OFFSET, TIP_OFFSET]),
    contact("gear", [-0.2, -TIP_OFFSET, TIP_OFFSET]),
    contact("gear", [-0.2, TIP_OFFSET, -TIP_OFFSET]),
    contact("gear", [-0.2, -TIP_OFFSET, -TIP_OFFSET]),
    contact("structure", [0, 0, 0]),
    contact("structure", [-0.08, TIP_OFFSET, TIP_OFFSET]),
    contact("structure", [-0.08, -TIP_OFFSET, TIP_OFFSET]),
    contact("structure", [-0.08, TIP_OFFSET, -TIP_OFFSET]),
    contact("structure", [-0.08, -TIP_OFFSET, -TIP_OFFSET]),
  ],
  battery: BATTERY,
};

/** Height of the CG above the ground when the model stands on its gear (springs relaxed), m. */
export const XWING_REST_HEIGHT_M = 0.1;

/** Standing on its tail: pitched up 90° (nose up), belly facing north. */
export const XWING_SPAWN: InitialState = {
  positionNed: [0, 0, -XWING_REST_HEIGHT_M],
  attitudeNedFrd: quatFromAxisAngle([0, 1, 0], Math.PI / 2),
};
