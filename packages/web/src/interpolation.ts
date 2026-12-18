// The browser renders at its own frame rate and interpolates between the last two state snapshots
// (docs/07-architecture.md section 4, "Browser transport"). Pure functions, no clock of their own.
import type { StateMessage } from "@drone-sim/protocol";

export interface Pose {
  posNed: [number, number, number];
  /** [w, x, y, z]. */
  qNedFrd: [number, number, number, number];
  motors: number[];
  /** Flap angles, rad, in the order of the aircraft message's flaps (#35); missing: neutral. */
  flaps?: number[];
}

/** Shortest-path spherical interpolation of unit quaternions [w, x, y, z]. */
export function slerp(
  a: readonly [number, number, number, number],
  b: readonly [number, number, number, number],
  t: number,
): [number, number, number, number] {
  let dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  // q and -q are the same rotation: take the short way round.
  const sign = dot < 0 ? -1 : 1;
  dot *= sign;
  let ka: number;
  let kb: number;
  if (dot > 0.9995) {
    // Nearly equal: the sine of the angle is ~0, a linear blend is exact to 1e-7 here.
    ka = 1 - t;
    kb = t * sign;
  } else {
    const theta = Math.acos(dot);
    const s = Math.sin(theta);
    ka = Math.sin((1 - t) * theta) / s;
    kb = (Math.sin(t * theta) / s) * sign;
  }
  const q: [number, number, number, number] = [
    ka * a[0] + kb * b[0],
    ka * a[1] + kb * b[1],
    ka * a[2] + kb * b[2],
    ka * a[3] + kb * b[3],
  ];
  const n = Math.hypot(...q);
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}

/** The pose a fraction `alpha` (0..1, clamped) of the way from snapshot `a` to snapshot `b`. */
export function interpolate(a: StateMessage, b: StateMessage, alpha: number): Pose {
  const t = Math.min(1, Math.max(0, alpha));
  const lerp = (x: number, y: number) => x + (y - x) * t;
  return {
    posNed: [
      lerp(a.pos_ned[0], b.pos_ned[0]),
      lerp(a.pos_ned[1], b.pos_ned[1]),
      lerp(a.pos_ned[2], b.pos_ned[2]),
    ],
    qNedFrd: slerp(a.q_ned_frd, b.q_ned_frd, t),
    motors: b.motors.map((m, i) => lerp(a.motors[i] ?? m, m)),
    flaps: (b.flap_angles ?? []).map((f, i) => lerp(a.flap_angles?.[i] ?? f, f)),
  };
}

/**
 * The last two snapshots and when they arrived. `pose(nowMs)` renders one snapshot behind: it
 * goes from the older to the newer one over the time between their arrivals, then holds the
 * newer. A snapshot with an earlier simulation time than the newest (a restart of the physics)
 * starts over instead of being interpolated across the jump.
 */
export class SnapshotBuffer {
  private prev: StateMessage | undefined;
  private prevAtMs = 0;
  private next: StateMessage | undefined;
  private nextAtMs = 0;

  push(state: StateMessage, nowMs: number): void {
    if (this.next !== undefined && state.t < this.next.t) {
      this.prev = undefined;
    } else {
      this.prev = this.next;
      this.prevAtMs = this.nextAtMs;
    }
    this.next = state;
    this.nextAtMs = nowMs;
  }

  get latest(): StateMessage | undefined {
    return this.next;
  }

  pose(nowMs: number): Pose | undefined {
    if (this.next === undefined) return undefined;
    if (this.prev === undefined) return interpolate(this.next, this.next, 1);
    const span = this.nextAtMs - this.prevAtMs;
    const alpha = span > 0 ? (nowMs - this.nextAtMs) / span : 1;
    return interpolate(this.prev, this.next, alpha);
  }
}
