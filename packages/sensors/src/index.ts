// Truth state → SensorFrame. No I/O. Firmware-agnostic: no firmware protocol lives here.
// Contracts: docs/07-architecture.md sections 3 and 4.
import type { Quat, Vec3 } from "@drone-sim/physics";

export { toSensorFrame } from "./truth-to-sensors.js";

/**
 * What the aircraft's sensors report for one simulation step. Every firmware link builds its
 * reply from this and nothing else. SI units; world frame NED, body frame FRD.
 */
export interface SensorFrame {
  /** Simulation time of this state in s. The physics owns it; the firmware follows it. */
  timeS: number;
  /** Body angular rate in rad/s, FRD. */
  gyroFrd: Vec3;
  /**
   * Specific force in m/s², FRD, as an accelerometer measures it: at rest it reads [0, 0, -g],
   * not zero.
   */
  accelFrd: Vec3;
  /** Position in m, NED, relative to the spawn point. */
  positionNed: Vec3;
  /** Velocity in m/s, NED. */
  velocityNed: Vec3;
  /** Attitude: rotates FRD body vectors into NED. Scalar first, [w, x, y, z]. */
  attitudeNedFrd: Quat;
  /** Battery terminal voltage and current, if the aircraft has a battery model. */
  battery?: { voltageV: number; currentA: number };
  /** Indicated airspeed in m/s, if the aircraft has an airspeed sensor. */
  airspeedMps?: number;
}
