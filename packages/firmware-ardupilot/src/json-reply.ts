// The JSON reply ArduPilot SITL expects (libraries/SITL/examples/JSON/readme.md, SIM_JSON.cpp).
import type { SensorFrame } from "@drone-sim/sensors";
import { NonFiniteValueError, type RcChannels } from "./link.js";

/** SITL reads RC input from rc.rc_1 … rc.rc_12 (SIM_JSON.cpp keytable). */
export const MAX_RC_CHANNELS = 12;

type Json = number | Json[] | { [key: string]: Json };

/**
 * Builds the newline-framed JSON line for one reply. Required fields: timestamp, imu.gyro,
 * imu.accel_body, position, velocity and quaternion. The attitude goes out as a quaternion only,
 * never as Euler angles, so 90° pitch (a hovering tailsitter) is not a singularity. The frames
 * match ArduPilot's (NED world, FRD body), so the values pass through unchanged. `rc` and the
 * optional sensors are added only when present.
 *
 * Throws `NonFiniteValueError` if any value is NaN or infinite: JSON.stringify would write `null`,
 * and SITL stops on a missing required field. Throws `RangeError` for more than 12 RC channels.
 */
export function encodeReply(s: SensorFrame, rc: RcChannels): string {
  const msg: { [key: string]: Json } = {
    timestamp: s.timeS,
    imu: { gyro: [...s.gyroFrd], accel_body: [...s.accelFrd] },
    position: [...s.positionNed],
    velocity: [...s.velocityNed],
    quaternion: [...s.attitudeNedFrd],
  };
  if (s.battery !== undefined) {
    msg.battery = { voltage: s.battery.voltageV, current: s.battery.currentA };
  }
  if (s.airspeedMps !== undefined) msg.airspeed = s.airspeedMps;
  if (rc.length > MAX_RC_CHANNELS) {
    throw new RangeError(`${rc.length} RC channels, SITL reads at most ${MAX_RC_CHANNELS}`);
  }
  if (rc.length > 0) {
    const channels: { [key: string]: Json } = {};
    rc.forEach((pwm, i) => {
      channels[`rc_${i + 1}`] = pwm;
    });
    msg.rc = channels;
  }
  assertFinite(msg, "");
  return `${JSON.stringify(msg)}\n`;
}

function assertFinite(v: Json, path: string): void {
  if (typeof v === "number") {
    if (!Number.isFinite(v)) throw new NonFiniteValueError(path, v);
  } else if (Array.isArray(v)) {
    v.forEach((x, i) => {
      assertFinite(x, `${path}[${i}]`);
    });
  } else {
    for (const [k, x] of Object.entries(v)) assertFinite(x, path === "" ? k : `${path}.${k}`);
  }
}
