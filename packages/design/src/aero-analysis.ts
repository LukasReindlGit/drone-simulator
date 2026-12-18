// What the baked aero tables say about wing-borne flight, before any flight: the stall speed and
// the neutral point (#36). Read straight off the tables' grid at zero sideslip. Pure, no I/O.
// See docs/08-aerodynamics-and-mass.md, "What the tables say about plane flight".
import type { AeroTables } from "./aero-tables.js";

/** Index of the grid value equal to x, or throws: the analysis reads grid points, not between them. */
function gridIndex(grid: readonly number[], x: number, what: string): number {
  const i = grid.indexOf(x);
  if (i < 0) throw new RangeError(`aero tables: the ${what} grid has no ${x}`);
  return i;
}

/** The β = 0 row of one coefficient at one baked airspeed, over the α grid. */
function row(tables: AeroTables, name: "CL" | "Cm", airspeedIndex: number): number[] {
  const b0 = gridIndex(tables.grid.betaDeg, 0, "sideslip");
  const r = tables.coefficients[name][airspeedIndex]?.[b0];
  if (r === undefined) throw new RangeError(`aero tables: no airspeed index ${airspeedIndex}`);
  return r;
}

/**
 * The largest lift coefficient at zero sideslip and one baked airspeed, over the α grid from 0° to
 * 90° (positive lift, the attached peak and the post-stall plateau both included): C_L,max of
 * that airspeed's lift curve. Named approximation: read at the grid points, so a peak between two
 * of them is cut to the larger neighbour.
 */
export function maxLiftCoefficient(tables: AeroTables, airspeedIndex: number): number {
  const cl = row(tables, "CL", airspeedIndex);
  let best = 0;
  tables.grid.alphaDeg.forEach((a, i) => {
    if (a >= 0 && a <= 90) best = Math.max(best, cl[i] ?? 0);
  });
  return best;
}

/** C_L,max at any airspeed: linear between the baked airspeeds, the end values outside them. */
function maxLiftAt(tables: AeroTables, airspeedMps: number): number {
  const v = tables.grid.airspeedMps;
  const n = v.length;
  if (airspeedMps <= (v[0] as number)) return maxLiftCoefficient(tables, 0);
  if (airspeedMps >= (v[n - 1] as number)) return maxLiftCoefficient(tables, n - 1);
  let i = 0;
  while ((v[i + 1] as number) < airspeedMps) i++;
  const f = (airspeedMps - (v[i] as number)) / ((v[i + 1] as number) - (v[i] as number));
  const a = maxLiftCoefficient(tables, i);
  return a + (maxLiftCoefficient(tables, i + 1) - a) * f;
}

/**
 * The level-flight stall speed, m/s: the speed at which the wing at C_L,max carries the weight,
 * V_s = √(2·W / (ρ·S·C_L,max)) (J. D. Anderson, Introduction to Flight, chapter 6, stalling speed),
 * with S the tables' reference area. C_L,max depends on the airspeed through the Reynolds number,
 * so V_s solves V = √(2W / (ρ·S·C_L,max(V))) by fixed-point iteration from the slowest baked
 * airspeed (C_L,max changes little with V, so it converges in a few steps). Named approximation:
 * the propellers' thrust carries none of the weight. Throws if the tables have no positive lift.
 */
export function stallSpeedMps(
  tables: AeroTables,
  weightN: number,
  airDensityKgPerM3: number,
): number {
  const s = tables.reference.areaM2;
  const speedFor = (clMax: number) => Math.sqrt((2 * weightN) / (airDensityKgPerM3 * s * clMax));
  if (!(maxLiftAt(tables, tables.grid.airspeedMps[0] as number) > 0)) {
    throw new RangeError("aero tables: no positive lift at zero sideslip");
  }
  let v = tables.grid.airspeedMps[0] as number;
  for (let i = 0; i < 100; i++) {
    const next = speedFor(maxLiftAt(tables, v));
    if (Math.abs(next - v) < 1e-9) return next;
    v = next;
  }
  return v;
}

/**
 * The neutral point's x, m (body FRD, from the nose datum), at one baked airspeed: the CG position
 * at which the pitching moment no longer changes with the lift. With the moment shifted from the
 * tables' reference point to a CG at x (M_cg = M_ref + (r_ref − r_cg) × F, the lift normal to the
 * body axis), C_m,cg = C_m,ref + C_L·(x_ref − x)/c̄, so dC_m,cg/dC_L = 0 at
 *   x_np = x_ref + c̄·(dC_m,ref/dα)/(dC_L/dα)
 * (the stick-fixed neutral point: R. C. Nelson, Flight Stability and Automatic Control, 2nd ed.
 * (1998), chapter 2; B. Etkin, L. D. Reid, Dynamics of Flight, 3rd ed. (1996), chapter 2). The slopes are taken at α = 0, β = 0 by
 * central differences over the neighbouring α grid points. Named approximation: the lift taken as
 * normal to the body axis (small α), and the derivative over the grid spacing.
 */
export function neutralPointX(tables: AeroTables, airspeedIndex: number): number {
  const alpha = tables.grid.alphaDeg;
  const i0 = gridIndex(alpha, 0, "angle of attack");
  const lo = i0 - 1;
  const hi = i0 + 1;
  if (lo < 0 || hi >= alpha.length) throw new RangeError("aero tables: α = 0 has no neighbours");
  const cl = row(tables, "CL", airspeedIndex);
  const cm = row(tables, "Cm", airspeedIndex);
  const dCl = (cl[hi] as number) - (cl[lo] as number);
  const dCm = (cm[hi] as number) - (cm[lo] as number);
  if (!(dCl > 0)) throw new RangeError("aero tables: the lift does not rise with α at α = 0");
  return tables.reference.pointBody[0] + (tables.reference.chordM * dCm) / dCl;
}

/** Static margin at one airspeed: how far the CG is ahead of the neutral point. */
export interface StaticMargin {
  airspeedMps: number;
  neutralPointX: number;
  /** (x_cg − x_np) / c̄: positive with the CG ahead of the neutral point (statically stable). */
  margin: number;
}

/**
 * The smallest static margin over the baked airspeeds at which the aircraft can fly on its wings
 * (from the stall speed `stallSpeedMps` up; the fastest one if the stall speed is above them all):
 * K_n = (x_cg − x_np)/c̄ (Nelson, chapter 2, with x forward). Negative means the CG is behind the
 * neutral point: statically unstable in pitch, and for an X wing by its symmetry in yaw too.
 */
export function smallestStaticMargin(
  tables: AeroTables,
  cgX: number,
  weightN: number,
  airDensityKgPerM3: number,
): StaticMargin {
  const vs = stallSpeedMps(tables, weightN, airDensityKgPerM3);
  const speeds = tables.grid.airspeedMps;
  const flown = speeds.map((v, i) => ({ v, i })).filter(({ v }) => v >= vs);
  const last = speeds.length - 1;
  const at = flown.length > 0 ? flown : [{ v: speeds[last] as number, i: last }];
  const margins = at.map(({ v, i }): StaticMargin => {
    const np = neutralPointX(tables, i);
    return { airspeedMps: v, neutralPointX: np, margin: (cgX - np) / tables.reference.chordM };
  });
  return margins.reduce((a, b) => (b.margin < a.margin ? b : a));
}
