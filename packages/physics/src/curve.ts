import type { Curve } from "@drone-sim/design";

/**
 * Reads a measured curve by linear interpolation between its points, holding the end values
 * outside them. Linear interpolation is the named approximation for anything between two
 * measured points; it adds no information the measurement does not have.
 */
export function interpolate(curve: Curve, x: number): number {
  const first = curve[0];
  const last = curve[curve.length - 1];
  if (first === undefined || last === undefined) throw new RangeError("empty curve");
  if (x <= first[0]) return first[1];
  if (x >= last[0]) return last[1];
  for (let i = 1; i < curve.length; i++) {
    const hi = curve[i] as readonly [number, number];
    if (x <= hi[0]) {
      const lo = curve[i - 1] as readonly [number, number];
      return lo[1] + ((hi[1] - lo[1]) * (x - lo[0])) / (hi[0] - lo[0]);
    }
  }
  return last[1];
}

/** Throws unless the curve has at least two finite points with strictly ascending x. */
export function checkCurve(curve: Curve, path: string): void {
  if (curve.length < 2) throw new RangeError(`${path}: needs at least two points`);
  curve.forEach((p, i) => {
    if (!Number.isFinite(p[0]) || !Number.isFinite(p[1])) {
      throw new RangeError(`${path}[${i}]: not finite`);
    }
    const prev = curve[i - 1];
    if (prev !== undefined && !(p[0] > prev[0])) {
      throw new RangeError(`${path}[${i}]: x must be strictly ascending`);
    }
  });
}
