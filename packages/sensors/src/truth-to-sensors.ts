import { type Environment, rotateInverse, type TruthState } from "@drone-sim/physics";
import type { SensorFrame } from "./index.js";

/**
 * Ideal sensors at the CG: what a perfect IMU, GPS and battery monitor would report for a truth
 * state. Noise, bias and an IMU offset from the CG are later refinements.
 *
 * The accelerometer measures specific force, f = a - g, the kinematic acceleration minus the
 * gravitational acceleration, resolved in the body frame: f_FRD = R⁻¹·(a_NED - [0, 0, g]).
 * Source: Groves, "Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems",
 * 2nd ed., chapter 2 (specific force). At rest a = 0, so a level body reads [0, 0, -g].
 */
export function toSensorFrame(truth: TruthState, env: Environment): SensorFrame {
  const a = truth.accelerationNed;
  return {
    timeS: truth.timeS,
    gyroFrd: truth.angularRateFrd,
    accelFrd: rotateInverse(truth.attitudeNedFrd, [a[0], a[1], a[2] - env.gravityMps2]),
    positionNed: truth.positionNed,
    velocityNed: truth.velocityNed,
    attitudeNedFrd: truth.attitudeNedFrd,
    battery: { voltageV: truth.battery.voltageV, currentA: truth.battery.currentA },
  };
}
