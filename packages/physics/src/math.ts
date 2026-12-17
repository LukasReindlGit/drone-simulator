// Small vector, matrix and quaternion helpers. Pure functions, no allocation tricks: clarity and
// determinism first (the same inputs always give bit-identical outputs).
import type { Mat3, Vec3 } from "@drone-sim/design";

/** A unit quaternion, scalar first: [w, x, y, z]. */
export type Quat = readonly [number, number, number, number];

export const ZERO3: Vec3 = [0, 0, 0];
export const IDENTITY_QUAT: Quat = [1, 0, 0, 0];

export function add(a: Vec3, b: Vec3): Vec3 {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

export function sub(a: Vec3, b: Vec3): Vec3 {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

export function scale(a: Vec3, s: number): Vec3 {
  return [a[0] * s, a[1] * s, a[2] * s];
}

export function dot(a: Vec3, b: Vec3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

export function cross(a: Vec3, b: Vec3): Vec3 {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

export function norm(a: Vec3): number {
  return Math.sqrt(dot(a, a));
}

export function mulMatVec(m: Mat3, v: Vec3): Vec3 {
  return [dot(m[0], v), dot(m[1], v), dot(m[2], v)];
}

export function determinant(m: Mat3): number {
  const [a, b, c] = m;
  return dot(a, cross(b, c));
}

/** Inverse by the adjugate (Cramer's rule). Throws for a singular matrix. */
export function invert(m: Mat3): Mat3 {
  const [a, b, c] = m;
  const det = determinant(m);
  if (det === 0 || !Number.isFinite(det)) throw new RangeError("matrix is singular");
  // Columns of the inverse are the cross products of the rows, divided by the determinant.
  const c0 = scale(cross(b, c), 1 / det);
  const c1 = scale(cross(c, a), 1 / det);
  const c2 = scale(cross(a, b), 1 / det);
  return [
    [c0[0], c1[0], c2[0]],
    [c0[1], c1[1], c2[1]],
    [c0[2], c1[2], c2[2]],
  ];
}

/** Hamilton product a ⊗ b. */
export function quatMul(a: Quat, b: Quat): Quat {
  const [aw, ax, ay, az] = a;
  const [bw, bx, by, bz] = b;
  return [
    aw * bw - ax * bx - ay * by - az * bz,
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
  ];
}

export function quatConjugate(q: Quat): Quat {
  return [q[0], -q[1], -q[2], -q[3]];
}

export function quatNormalize(q: Quat): Quat {
  const n = Math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  if (n === 0 || !Number.isFinite(n)) throw new RangeError("cannot normalize quaternion");
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}

/** Rotation by `angleRad` about the unit vector `axis`, right-handed. */
export function quatFromAxisAngle(axis: Vec3, angleRad: number): Quat {
  const s = Math.sin(angleRad / 2);
  return [Math.cos(angleRad / 2), axis[0] * s, axis[1] * s, axis[2] * s];
}

/** Rotates v by q: q ⊗ (0, v) ⊗ q*. With an NED-from-FRD attitude this takes FRD to NED. */
export function rotate(q: Quat, v: Vec3): Vec3 {
  const r = quatMul(quatMul(q, [0, v[0], v[1], v[2]]), quatConjugate(q));
  return [r[1], r[2], r[3]];
}

/** Rotates v by the inverse of q. With an NED-from-FRD attitude this takes NED to FRD. */
export function rotateInverse(q: Quat, v: Vec3): Vec3 {
  return rotate(quatConjugate(q), v);
}
