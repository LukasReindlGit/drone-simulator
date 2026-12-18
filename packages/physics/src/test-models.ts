// Hand-written SimModels for the tests. The numbers are illustrative test values chosen for easy
// hand calculation, not measurements of real parts. The thrust curve is the example motor of
// docs/07-architecture.md section 6.
import type { BatteryModel, ContactPoint, Rotor, SimModel, Vec3 } from "@drone-sim/design";
import { STANDARD_GRAVITY_MPS2 } from "./forces.js";

export const THRUST_CURVE_N = [
  [0, 0],
  [0.5, 4.1],
  [1, 9.8],
] as const;
export const TORQUE_CURVE_NM = [
  [0, 0],
  [0.5, 0.06],
  [1, 0.15],
] as const;
export const CURRENT_CURVE_A = [
  [0, 0],
  [0.5, 4],
  [1, 14],
] as const;

export const BATTERY: BatteryModel = {
  capacityAh: 1.5,
  openCircuitVoltageV: [
    [0, 13.2],
    [0.1, 14.4],
    [0.9, 16.2],
    [1, 16.8],
  ],
  internalResistanceOhm: 0.04,
};

function rotor(actuatorId: string, positionBody: Vec3, axis: Vec3, spin: 1 | -1): Rotor {
  return {
    actuatorId,
    positionBody,
    thrustAxisBody: axis,
    spin,
    thrustCurveN: THRUST_CURVE_N,
    torqueCurveNm: TORQUE_CURVE_NM,
    currentCurveA: CURRENT_CURVE_A,
  };
}

function gear(positionBody: Vec3): ContactPoint {
  return {
    kind: "gear",
    positionBody,
    stiffnessNPerM: 2000,
    dampingNsPerM: 30,
    frictionCoefficient: 0.5,
  };
}

const UP: Vec3 = [0, 0, -1];

/**
 * A 1 kg quad X with the CG at [0.1, 0, 0.02] from the datum. Rotors 0.1 m forward/back and
 * left/right of the CG, 0.02 m above it, thrusting up, in ArduCopter's quad X order (motor1 front
 * right CCW, motor2 rear left CCW, motor3 front left CW, motor4 rear right CW). CCW seen from above
 * is right-handed about the up axis, so spin +1. Four legs 0.06 m below the CG.
 */
export const QUAD: SimModel = {
  massKg: 1,
  cgBody: [0.1, 0, 0.02],
  inertiaBody: [
    [0.01, 0, 0],
    [0, 0.012, 0],
    [0, 0, 0.02],
  ],
  rotors: [
    rotor("motor1", [0.2, 0.1, 0], UP, 1),
    rotor("motor2", [0, -0.1, 0], UP, 1),
    rotor("motor3", [0.2, -0.1, 0], UP, -1),
    rotor("motor4", [0, 0.1, 0], UP, -1),
  ],
  contacts: [
    gear([0.2, 0.1, 0.08]),
    gear([0.2, -0.1, 0.08]),
    gear([0, 0.1, 0.08]),
    gear([0, -0.1, 0.08]),
  ],
  battery: BATTERY,
};

/** CG height (NED down) of QUAD resting level on its legs, before the springs compress. */
export const QUAD_TOUCHDOWN_DOWN_M = -0.06;

/** Command at which one QUAD rotor gives a quarter of the weight: on the first curve segment. */
export const QUAD_HOVER_COMMAND = (QUAD.massKg * STANDARD_GRAVITY_MPS2) / 4 / (4.1 / 0.5);

const FORWARD: Vec3 = [1, 0, 0];

/**
 * The same quad turned into a tailsitter: the rotors thrust along body +x (forward in cruise),
 * so it hovers at 90° pitch. Legs at the tail, 0.1 m behind the CG.
 */
export const TAILSITTER: SimModel = {
  ...QUAD,
  rotors: [
    rotor("motor1", [0.2, 0.1, -0.08], FORWARD, 1),
    rotor("motor2", [0.2, -0.1, 0.12], FORWARD, 1),
    rotor("motor3", [0.2, -0.1, -0.08], FORWARD, -1),
    rotor("motor4", [0.2, 0.1, 0.12], FORWARD, -1),
  ],
  contacts: [
    gear([0, 0.1, -0.08]),
    gear([0, -0.1, -0.08]),
    gear([0, 0.1, 0.12]),
    gear([0, -0.1, 0.12]),
  ],
};
