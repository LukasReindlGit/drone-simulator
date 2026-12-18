// What the HUD and the camera read from a state: rotations of body vectors into NED, the height of
// the aircraft's lowest point above the ground, speeds and the heading. Pure, NED/FRD and SI like
// the simulation (docs/07-architecture.md section 5); the render world comes later, in `coords.ts`.
import type { Q4, V3 } from "./coords.js";

/**
 * The body (FRD) vector v in NED, rotated by the attitude q = [w, x, y, z] (body → NED):
 * v' = v + 2w (u × v) + 2 u × (u × v), with u the vector part of q.
 */
export function rotate([w, x, y, z]: Q4, [vx, vy, vz]: V3): [number, number, number] {
  // t = 2 (u × v)
  const tx = 2 * (y * vz - z * vy);
  const ty = 2 * (z * vx - x * vz);
  const tz = 2 * (x * vy - y * vx);
  // v' = v + w t + u × t
  return [
    vx + w * tx + (y * tz - z * ty),
    vy + w * ty + (z * tx - x * tz),
    vz + w * tz + (x * ty - y * tx),
  ];
}

/**
 * Height of the aircraft's lowest point above the ground (the plane NED down = 0), m: the CG at
 * `posNed` plus each point of `pointsFromCg` (body FRD, relative to the CG) turned by `q`. Never
 * below 0. Without points, the CG's height.
 */
export function heightAboveGround(posNed: V3, q: Q4, pointsFromCg: readonly V3[]): number {
  let lowest = posNed[2];
  for (const p of pointsFromCg) lowest = Math.max(lowest, posNed[2] + rotate(q, p)[2]);
  return Math.max(0, -lowest);
}

/** Speed over the ground (north and east), m/s. */
export function groundSpeed(velNed: V3): number {
  return Math.hypot(velNed[0], velNed[1]);
}

/** Climb rate, m/s, positive up. */
export function climbRate(velNed: V3): number {
  return velNed[2] === 0 ? 0 : -velNed[2];
}

/**
 * How far the nose (body x) is from straight up, degrees: 0 for a tailsitter standing on its tail
 * in hover, 90 with the nose level, as in plane flight. acos of the nose's up component.
 */
export function tiltDeg(q: Q4): number {
  const up = -rotate(q, [1, 0, 0])[2];
  return (Math.acos(Math.min(1, Math.max(-1, up))) * 180) / Math.PI;
}

/**
 * The horizontal direction the aircraft faces, as a unit [north, east], or undefined when it cannot
 * be told (lying on its back). For an aircraft that flies on its wings that is the nose (body x);
 * a tailsitter in hover points its nose up and faces with its belly (body z), and leans from one
 * into the other through the transition. Both project onto the same horizontal direction at every
 * pitch between, so their sum does: |x_h + z_h| = cos θ + sin θ ≥ 1 for a pitch θ of 0..90°.
 */
export function heading(q: Q4): [number, number] | undefined {
  const x = rotate(q, [1, 0, 0]);
  const z = rotate(q, [0, 0, 1]);
  const n = x[0] + z[0];
  const e = x[1] + z[1];
  const len = Math.hypot(n, e);
  return len < 0.2 ? undefined : [n / len, e / len];
}
