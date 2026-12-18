// Aerodynamics from the baked tables (#15): the table-based aero force source, with the moments
// shifted from the tables' reference point to the current CG and the propellers' slipstream (prop
// wash) blown over the wing area behind them. No I/O. Body FRD, SI units; angles in the tables in
// degrees. See docs/08-aerodynamics-and-mass.md, "In flight".
import type { AeroModel, AeroTables, Rotor, Vec3 } from "@drone-sim/design";
import { interpolate } from "./curve.js";
import type { ForceSource } from "./forces.js";
import { add, cross, dot, norm, rotate, rotateInverse, scale, sub, ZERO3 } from "./math.js";

const DEG = 180 / Math.PI;

/** The six coefficients at one flow condition. */
export interface Coefficients {
  CL: number;
  CD: number;
  CY: number;
  Cl: number;
  Cm: number;
  Cn: number;
}

/**
 * Where x falls in an ascending grid: the lower index and the fraction towards the next point.
 * Outside the grid the end value holds (fraction 0 at the first point, 1 at the last).
 */
function bracket(grid: readonly number[], x: number): { i: number; f: number } {
  const n = grid.length;
  const first = grid[0] as number;
  const last = grid[n - 1] as number;
  if (n === 1 || x <= first) return { i: 0, f: 0 };
  if (x >= last) return { i: n - 2, f: 1 };
  let lo = 0;
  let hi = n - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if ((grid[mid] as number) <= x) lo = mid;
    else hi = mid;
  }
  const g0 = grid[lo] as number;
  const g1 = grid[hi] as number;
  return { i: lo, f: (x - g0) / (g1 - g0) };
}

/**
 * The tables at (α, β, V) by trilinear interpolation between the eight surrounding grid points.
 * Named approximation, as for the measured curves: linear between samples. Outside the airspeed
 * grid the coefficients of the nearest baked airspeed hold (below the slowest one the force goes
 * to zero with q anyway; above the fastest the Reynolds number effect is small). α and β cover
 * every direction (-180..180°, -90..90°), so they are never outside.
 */
export function interpolateTables(
  tables: AeroTables,
  alphaDeg: number,
  betaDeg: number,
  airspeedMps: number,
): Coefficients {
  const g = tables.grid;
  const a = bracket(g.alphaDeg, alphaDeg);
  const b = bracket(g.betaDeg, betaDeg);
  const v = bracket(g.airspeedMps, airspeedMps);
  const a1 = Math.min(a.i + 1, g.alphaDeg.length - 1);
  const b1 = Math.min(b.i + 1, g.betaDeg.length - 1);
  const v1 = Math.min(v.i + 1, g.airspeedMps.length - 1);
  const read = (t: number[][][]): number => {
    const at = (iv: number, ib: number, ia: number) => t[iv]?.[ib]?.[ia] as number;
    const lerp = (x: number, y: number, f: number) => x + (y - x) * f;
    const alongAlpha = (iv: number, ib: number) => lerp(at(iv, ib, a.i), at(iv, ib, a1), a.f);
    const alongBeta = (iv: number) => lerp(alongAlpha(iv, b.i), alongAlpha(iv, b1), b.f);
    return lerp(alongBeta(v.i), alongBeta(v1), v.f);
  };
  const c = tables.coefficients;
  return {
    CL: read(c.CL),
    CD: read(c.CD),
    CY: read(c.CY),
    Cl: read(c.Cl),
    Cm: read(c.Cm),
    Cn: read(c.Cn),
  };
}

/**
 * Airspeed, angle of attack and sideslip of the aircraft's velocity through the air, body FRD:
 * V = |v|, α = atan2(w, u), β = asin(v/V). Stevens and Lewis, Aircraft Control and Simulation, 3rd
 * ed., eq. 2.3-6 (u = V cos α cos β, v = V sin β, w = V sin α cos β), the convention of the tables.
 */
export function airData(velocityBody: Vec3): {
  airspeedMps: number;
  alphaDeg: number;
  betaDeg: number;
} {
  const airspeedMps = norm(velocityBody);
  if (airspeedMps === 0) return { airspeedMps, alphaDeg: 0, betaDeg: 0 };
  const [u, v, w] = velocityBody;
  const sinBeta = Math.min(1, Math.max(-1, v / airspeedMps));
  return { airspeedMps, alphaDeg: Math.atan2(w, u) * DEG, betaDeg: Math.asin(sinBeta) * DEG };
}

/**
 * Lift, drag and side force coefficients (wind axes) to body-axis force coefficients: the inverse
 * of the bake's conversion. Wind axes are the stability axes turned by β about z, stability axes
 * the body axes turned by α about y (Stevens and Lewis, section 2.3). With X_w = -C_D, Y_w = C_Y,
 * Z_s = -C_L: X_s = cos β·X_w - sin β·Y_w, Y = sin β·X_w + cos β·Y_w, X = cos α·X_s - sin α·Z_s,
 * Z = sin α·X_s + cos α·Z_s.
 */
export function windToBody(
  c: Pick<Coefficients, "CL" | "CD" | "CY">,
  alphaDeg: number,
  betaDeg: number,
): Vec3 {
  const alpha = alphaDeg / DEG;
  const beta = betaDeg / DEG;
  const ca = Math.cos(alpha);
  const sa = Math.sin(alpha);
  const cb = Math.cos(beta);
  const sb = Math.sin(beta);
  const xw = -c.CD;
  const yw = c.CY;
  const zs = -c.CL;
  const xs = cb * xw - sb * yw;
  return [ca * xs - sa * zs, sb * xw + cb * yw, sa * xs + ca * zs];
}

/**
 * The tables' force (N, body FRD) and moment (N·m, body FRD, about the tables' reference point) for
 * the aircraft moving through still air at `velocityBody`: F = q·S·C_F, M = q·S·(b·C_l, c·C_m,
 * b·C_n) with q = ½·ρ·V².
 */
export function tableWrench(
  tables: AeroTables,
  velocityBody: Vec3,
  densityKgPerM3: number,
): { forceBody: Vec3; momentRefBody: Vec3 } {
  const air = airData(velocityBody);
  if (air.airspeedMps === 0) return { forceBody: ZERO3, momentRefBody: ZERO3 };
  const c = interpolateTables(tables, air.alphaDeg, air.betaDeg, air.airspeedMps);
  const ref = tables.reference;
  const qS = 0.5 * densityKgPerM3 * air.airspeedMps * air.airspeedMps * ref.areaM2;
  return {
    forceBody: scale(windToBody(c, air.alphaDeg, air.betaDeg), qS),
    momentRefBody: [qS * ref.spanM * c.Cl, qS * ref.chordM * c.Cm, qS * ref.spanM * c.Cn],
  };
}

/**
 * A moment about one point moved to another: the forces act where they act, so about the CG
 * M_cg = M_ref + (r_ref - r_cg) × F (moment of a force about a point; Meriam and Kraige, Statics,
 * on force-couple systems). This is why the tables stay valid when the CG moves.
 */
export function shiftMoment(momentRef: Vec3, forceBody: Vec3, refBody: Vec3, cgBody: Vec3): Vec3 {
  return add(momentRef, cross(sub(refBody, cgBody), forceBody));
}

/**
 * Induced velocity at a propeller disc from momentum theory with the flow through and across it:
 * T = 2·ρ·A·vᵢ·√(V_e² + (V_a + vᵢ)²), with V_a the aircraft's speed along the thrust axis (air
 * coming into the disc from the front) and V_e the speed across it. Glauert's formula, as in J. G.
 * Leishman, Principles of Helicopter Aerodynamics, 2nd ed. (2006), chapter 2, momentum theory in
 * forward flight (after H. Glauert, ARC R&M 1111, 1926); in hover it is
 * vᵢ = √(T/(2ρA)). Solved by bisection on 0 ≤ vᵢ ≤ |V_a| + √(T/(2ρA)): at the upper end the
 * formula's thrust is at least T. Named approximation: in descent through its own wake (vortex ring state)
 * momentum theory does not hold, and the bisection returns one root of the formula anyway.
 */
export function inducedVelocityMps(
  thrustN: number,
  discAreaM2: number,
  densityKgPerM3: number,
  axialMps: number,
  edgewiseMps: number,
): number {
  if (!(thrustN > 0)) return 0;
  const c = thrustN / (2 * densityKgPerM3 * discAreaM2);
  const f = (v: number) => v * Math.sqrt(edgewiseMps * edgewiseMps + (axialMps + v) ** 2) - c;
  let lo = 0;
  let hi = Math.abs(axialMps) + Math.sqrt(c);
  if (f(hi) <= 0) return hi;
  // 48 halvings: the result is exact to hi/2⁴⁸, far below anything the tables resolve.
  for (let k = 0; k < 48; k++) {
    const mid = (lo + hi) / 2;
    if (f(mid) > 0) hi = mid;
    else lo = mid;
  }
  return (lo + hi) / 2;
}

/**
 * The aero force source. For the whole aircraft, the tables at the velocity of their reference
 * point through still air (named approximation: no wind yet; the tables have no rate derivatives,
 * so the rotation only enters through that point's velocity), with the moment moved to the CG.
 *
 * Prop wash: for each rotor's washed wing area A_w (`SimModel.aero.washed`, from design) the force
 * is that of the same area in the local flow instead of the free stream. The local flow is the
 * area's own velocity through the air plus the slipstream, w = vᵢ·w(x)/vᵢ along the thrust axis,
 * with vᵢ from the rotor's current thrust (`inducedVelocityMps`). Named approximation: the wing
 * area in the slipstream feels the whole aircraft's force per unit of wing area, i.e. the tables'
 * force times A_w over the planform area of all panels (exact if the whole aircraft were in the
 * slipstream), acting at the area's centroid: ΔF = (A_w/A)·(F(v_local) - F(v_free)).
 */
export function aeroSource(aero: AeroModel, rotors: readonly Rotor[], cgBody: Vec3): ForceSource {
  const { tables, panelAreaM2 } = aero;
  const ref = tables.reference.pointBody;
  const refArm = sub(ref, cgBody);
  const washed = aero.washed.map((w) => {
    const rotor = rotors[w.rotor];
    if (rotor === undefined || rotor.propDiameterM === undefined) {
      throw new RangeError(`aero.washed: rotor ${w.rotor} has no propeller`);
    }
    const radius = rotor.propDiameterM / 2;
    return {
      ...w,
      rotor,
      index: w.rotor,
      discAreaM2: Math.PI * radius * radius,
      arm: sub(w.centroidBody, cgBody),
      rotorArm: sub(rotor.positionBody, cgBody),
      fraction: w.areaM2 / panelAreaM2,
    };
  });
  return {
    name: "aero",
    wrench: (state, motorCommands, env) => {
      const q = state.attitudeNedFrd;
      const omega = state.angularRateFrd;
      const rho = env.airDensityKgPerM3;
      const vCg = rotateInverse(q, state.velocityNed);
      const velocityAt = (arm: Vec3) => add(vCg, cross(omega, arm));
      const whole = tableWrench(tables, velocityAt(refArm), rho);
      let force = whole.forceBody;
      let moment = shiftMoment(whole.momentRefBody, whole.forceBody, ref, cgBody);
      for (const w of washed) {
        const thrustN = interpolate(w.rotor.thrustCurveN, motorCommands[w.index] ?? 0);
        const axis = w.rotor.thrustAxisBody;
        const vRotor = velocityAt(w.rotorArm);
        const axial = dot(vRotor, axis);
        const edgewise = norm(sub(vRotor, scale(axis, axial)));
        const vi = inducedVelocityMps(thrustN, w.discAreaM2, rho, axial, edgewise);
        if (vi === 0) continue;
        const vFree = velocityAt(w.arm);
        const vLocal = add(vFree, scale(axis, vi * w.velocityRatio));
        const delta = scale(
          sub(
            tableWrench(tables, vLocal, rho).forceBody,
            tableWrench(tables, vFree, rho).forceBody,
          ),
          w.fraction,
        );
        force = add(force, delta);
        moment = add(moment, cross(w.arm, delta));
      }
      return { forceNed: rotate(q, force), momentFrd: moment };
    },
  };
}
