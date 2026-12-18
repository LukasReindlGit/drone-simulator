// Section lift and drag over the whole circle of angles of attack, from an airfoil polar that only
// covers attached flow (XFOIL's range, up to stall). Pure, no I/O. Angles in radians.
//
// Stall to 90°: Viterna and Corrigan, "Fixed pitch rotor performance of large horizontal axis wind
// turbines", NASA CP-2230, 1982, pp. 69-85; the form used here is the one restated in Tangler and
// Kocurek, "Wind turbine post-stall airfoil performance characteristics guidelines for blade-element
// momentum methods", NREL/CP-500-36900, 2005, eqs. 1-6.
//
// 90° to 180°: the flow comes from the trailing edge. Named approximation: the section behaves as the
// mirror image of its forward-flow self, C_L(π - α) = -C_L(α), C_D(π - α) = C_D(α), which is exact
// for a flat plate's normal-force model (C_N = C_D,max·sin α) and ignores that a sharp trailing edge
// stalls earlier than a round leading edge.

/** One point of an airfoil polar. */
export interface PolarPoint {
  alphaRad: number;
  cl: number;
  cd: number;
}

/** A section's lift and drag at any angle of attack. */
export interface SectionCoefficients {
  cl: number;
  cd: number;
}

/** Viterna and Corrigan's maximum drag coefficient at 90°: 1.11 + 0.018·AR, for AR ≤ 50. */
export function viternaCdMax(aspectRatio: number): number {
  return 1.11 + 0.018 * Math.min(aspectRatio, 50);
}

/**
 * The Viterna–Corrigan extrapolation from a stall point (α_s, C_L,s, C_D,s), 0 < α_s < α ≤ π/2:
 *   C_D = B1·sin²α + B2·cos α,          B1 = C_D,max, B2 = (C_D,s - C_D,max·sin²α_s) / cos α_s
 *   C_L = A1·sin 2α + A2·cos²α / sin α,  A1 = B1 / 2, A2 = (C_L,s - C_D,max·sin α_s·cos α_s)·sin α_s / cos²α_s
 */
export function viterna(alphaRad: number, stall: PolarPoint, cdMax: number): SectionCoefficients {
  const ss = Math.sin(stall.alphaRad);
  const cs = Math.cos(stall.alphaRad);
  const b1 = cdMax;
  const b2 = (stall.cd - cdMax * ss * ss) / cs;
  const a1 = b1 / 2;
  const a2 = ((stall.cl - cdMax * ss * cs) * ss) / (cs * cs);
  const s = Math.sin(alphaRad);
  const c = Math.cos(alphaRad);
  return { cl: a1 * Math.sin(2 * alphaRad) + (a2 * c * c) / s, cd: b1 * s * s + b2 * c };
}

function interpolate(polar: readonly PolarPoint[], alphaRad: number): SectionCoefficients {
  let i = 1;
  while (i < polar.length - 1 && (polar[i]?.alphaRad ?? 0) < alphaRad) i++;
  const a = polar[i - 1] as PolarPoint;
  const b = polar[i] as PolarPoint;
  const t = (alphaRad - a.alphaRad) / (b.alphaRad - a.alphaRad);
  return { cl: a.cl + (b.cl - a.cl) * t, cd: a.cd + (b.cd - a.cd) * t };
}

/**
 * A section's coefficients over -π..π from a polar that covers its attached flow, sorted by angle,
 * with its first point at or below 0 (the negative stall) and its last at or above 0 (the positive
 * stall). Inside the polar: linear interpolation. Beyond either end up to ±π/2: Viterna–Corrigan
 * from that end (the negative side by the mirror α → -α). Beyond ±π/2: the trailing-edge-first
 * mirror described at the top of this file.
 */
export function fullRangeSection(
  polar: readonly PolarPoint[],
  aspectRatio: number,
): (alphaRad: number) => SectionCoefficients {
  if (polar.length < 2) throw new Error("fullRangeSection: the polar needs at least two points");
  for (let i = 1; i < polar.length; i++) {
    if ((polar[i]?.alphaRad ?? 0) <= (polar[i - 1]?.alphaRad ?? 0)) {
      throw new Error("fullRangeSection: the polar's angles must be strictly ascending");
    }
  }
  const first = polar[0] as PolarPoint;
  const last = polar[polar.length - 1] as PolarPoint;
  if (first.alphaRad > 0 || last.alphaRad < 0 || last.alphaRad >= Math.PI / 2) {
    throw new Error("fullRangeSection: the polar must span 0 and stay inside ±90°");
  }
  if (first.alphaRad <= -Math.PI / 2) {
    throw new Error("fullRangeSection: the polar must span 0 and stay inside ±90°");
  }
  const cdMax = viternaCdMax(aspectRatio);
  const negativeStall: PolarPoint = { alphaRad: -first.alphaRad, cl: -first.cl, cd: first.cd };

  const forward = (alphaRad: number): SectionCoefficients => {
    if (alphaRad > last.alphaRad) return viterna(alphaRad, last, cdMax);
    if (alphaRad < first.alphaRad) {
      const m = viterna(-alphaRad, negativeStall, cdMax);
      return { cl: -m.cl, cd: m.cd };
    }
    return interpolate(polar, alphaRad);
  };

  return (alphaRad: number) => {
    // Wrap into -π..π.
    const a = alphaRad - 2 * Math.PI * Math.round(alphaRad / (2 * Math.PI));
    if (a > Math.PI / 2 || a < -Math.PI / 2) {
      const m = forward((a > 0 ? Math.PI : -Math.PI) - a);
      return { cl: -m.cl, cd: m.cd };
    }
    return forward(a);
  };
}
