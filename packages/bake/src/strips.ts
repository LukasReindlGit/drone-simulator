// The quick bake's strip build-up: every panel is cut into spanwise strips, each strip takes the part
// of the air-relative velocity that lies in its section plane and gets its force from a section
// model, and the forces and their moments about the reference point are summed. Pure, no I/O. Body
// FRD, SI units, coefficients on the reference values of the geometry. See docs/08, "Quick bake".
import type { Vec3 } from "@drone-sim/design";
import type { AeroPanel, AeroReference } from "./geometry.js";
import { panelAreaM2, panelSpanM } from "./geometry.js";
import type { PolarPoint, SectionCoefficients } from "./poststall.js";

/** Strips per panel. */
export const STRIPS_PER_PANEL = 24;

export const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const scale = (a: Vec3, s: number): Vec3 => [a[0] * s, a[1] * s, a[2] * s];
export const dot = (a: Vec3, b: Vec3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross = (a: Vec3, b: Vec3): Vec3 => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const lerp = (a: Vec3, b: Vec3, t: number): Vec3 => add(a, scale(sub(b, a), t));

/**
 * Unit vector of the aircraft's velocity through the air, body FRD: (cos α cos β, sin β, sin α cos β),
 * Stevens and Lewis, Aircraft Control and Simulation, 3rd ed., eq. 2.3-6. The air flows past the
 * aircraft the other way.
 */
export function velocityDirection(alphaRad: number, betaRad: number): Vec3 {
  const cb = Math.cos(betaRad);
  return [Math.cos(alphaRad) * cb, Math.sin(betaRad), Math.sin(alphaRad) * cb];
}

/**
 * A panel's section frame. Chords lie along body x, so the chord direction from leading to trailing
 * edge is t = (-1, 0, 0); the span direction s is the root-to-tip direction with its x part dropped;
 * the normal is n = s × x, the side the section's positive lift points to (up, -z, for a right wing
 * lying flat). A cambered airfoil would have its suction side towards n.
 */
export function panelFrame(p: AeroPanel): { t: Vec3; s: Vec3; n: Vec3 } {
  const dy = p.tipLeadingEdge[1] - p.rootLeadingEdge[1];
  const dz = p.tipLeadingEdge[2] - p.rootLeadingEdge[2];
  const len = Math.hypot(dy, dz);
  const s: Vec3 = [0, dy / len, dz / len];
  return { t: [-1, 0, 0], s, n: cross(s, [1, 0, 0]) };
}

/** A force and its moment about the reference point, both as coefficient vectors (moment in m). */
export interface ForceMoment {
  /** Force / (q·S), body FRD. */
  force: Vec3;
  /** Moment / (q·S), body FRD, m: divide by b or c for the moment coefficients. */
  moment: Vec3;
}

export const ZERO: ForceMoment = { force: [0, 0, 0], moment: [0, 0, 0] };

export function sumForces(parts: readonly ForceMoment[]): ForceMoment {
  return parts.reduce(
    (acc, p) => ({ force: add(acc.force, p.force), moment: add(acc.moment, p.moment) }),
    ZERO,
  );
}

/**
 * Where along the chord a strip's force acts, as a fraction of the chord from the leading edge.
 * Attached flow (|α| up to the stall angle on that side): the quarter chord, the centre of pressure
 * of a symmetric section in thin-airfoil theory (Anderson, Fundamentals of Aerodynamics, 5th ed.,
 * section 4.7). At 90° the mid-chord, where a flat plate's normal force acts by symmetry. In between:
 * linear in |α|, a named approximation. Beyond 90° (flow from the trailing edge): the mirror image,
 * 1 - x(π - |α|), matching the mirrored section of poststall.ts.
 */
export function pressureCentre(alphaRad: number, stallPos: number, stallNeg: number): number {
  const a = Math.abs(alphaRad);
  if (a > Math.PI / 2) return 1 - pressureCentre(Math.PI - a, stallPos, stallNeg);
  const stall = alphaRad >= 0 ? stallPos : stallNeg;
  if (a <= stall) return 0.25;
  return 0.25 + (0.25 * (a - stall)) / (Math.PI / 2 - stall);
}

/** What a panel needs from the section side: coefficients at any α, and the stall angles (> 0). */
export interface PanelSection {
  section: (alphaRad: number) => SectionCoefficients;
  stallPosRad: number;
  stallNegRad: number;
}

/**
 * Force and moment of one panel for the air-relative flow of unit speed coming from `-velocity`.
 * Each strip (span fraction η at its middle, width b/N, chord c(η) linear from root to tip) sees the
 * in-plane flow w_t = -v·t, w_n = -v·n: the spanwise part is dropped (independence principle, a named
 * approximation for swept and yawed sections). Its angle of attack is α_s = atan2(w_n, w_t), its
 * dynamic pressure q·(w_t² + w_n²). Lift is perpendicular to the in-plane flow, drag along it:
 *   ΔC_F = (w_t² + w_n²)·c·Δb/S·(c_l·e_L + c_d·e_D),  e_D = cos α_s·t + sin α_s·n,
 *   e_L = -sin α_s·t + cos α_s·n,
 * acting at the centre of pressure on the strip's chord (`pressureCentre`).
 *
 * `angleFactor` scales α_s before anything else (the in-plane flow is turned to the new angle, its
 * speed kept): the downwash and sidewash of the other X, see `interferenceFactor`.
 */
export function panelForce(
  panel: AeroPanel,
  ps: PanelSection,
  velocity: Vec3,
  ref: AeroReference,
  angleFactor = 1,
  strips = STRIPS_PER_PANEL,
): ForceMoment {
  const { t, n } = panelFrame(panel);
  const air = scale(velocity, -1);
  const wt = dot(air, t);
  const wn = dot(air, n);
  const w2 = wt * wt + wn * wn;
  if (w2 < 1e-24) return ZERO;
  const alpha = angleFactor * Math.atan2(wn, wt);
  const { cl, cd } = ps.section(alpha);
  const eD = add(scale(t, Math.cos(alpha)), scale(n, Math.sin(alpha)));
  const eL = add(scale(t, -Math.sin(alpha)), scale(n, Math.cos(alpha)));
  const perArea = add(scale(eL, cl), scale(eD, cd));
  const xcp = pressureCentre(alpha, ps.stallPosRad, ps.stallNegRad);
  const width = panelSpanM(panel) / strips;
  let force: Vec3 = [0, 0, 0];
  let moment: Vec3 = [0, 0, 0];
  for (let j = 0; j < strips; j++) {
    const eta = (j + 0.5) / strips;
    const chord = panel.rootChordM + (panel.tipChordM - panel.rootChordM) * eta;
    const le = lerp(panel.rootLeadingEdge, panel.tipLeadingEdge, eta);
    const f = scale(perArea, (w2 * chord * width) / ref.areaM2);
    const at = add(le, scale(t, xcp * chord));
    force = add(force, f);
    moment = add(moment, cross(sub(at, ref.pointBody), f));
  }
  return { force, moment };
}

/** The 2D lift slope of thin-airfoil theory, c_l = 2π·α (Anderson, section 4.7): AVL's 2D limit. */
export const THIN_AIRFOIL: PanelSection = {
  section: (a) => ({ cl: 2 * Math.PI * a, cd: 0 }),
  stallPosRad: Math.PI / 2,
  stallNegRad: Math.PI / 2,
};

/**
 * The linear 3D section of a panel with slope ratio k: c_l = k·2π·α, no drag; beyond ±90° the same
 * trailing-edge-first mirror as poststall.ts, c_l(π - α) = -c_l(α).
 */
export function linearSection(k: number): PanelSection {
  return {
    ...THIN_AIRFOIL,
    // -c_l(π - α) = -k·2π·(π - α) = k·2π·(α - π); likewise k·2π·(α + π) below -90°.
    section: (a) => {
      const shifted = a > Math.PI / 2 ? a - Math.PI : a < -Math.PI / 2 ? a + Math.PI : a;
      return { cl: k * 2 * Math.PI * shifted, cd: 0 };
    },
  };
}

/**
 * How much of force `a` there is in force `b`, along the panel normal n, least squares over pairs:
 * Σ (a·n)(b·n) / Σ (b·n)².
 */
export function normalForceRatio(panel: AeroPanel, pairs: readonly { a: Vec3; b: Vec3 }[]): number {
  const { n } = panelFrame(panel);
  let num = 0;
  let den = 0;
  for (const p of pairs) {
    const b = dot(p.b, n);
    num += dot(p.a, n) * b;
    den += b * b;
  }
  if (!(den > 0)) throw new Error(`normal force ratio of ${panel.id}: no normal force to compare`);
  return num / den;
}

/**
 * The ratio k of a panel's 3D normal-force slope to its 2D one: AVL's normal force on the panel, flown
 * with its own component only, over the strip model's with thin-airfoil sections, at the same small
 * perturbations. Below 1 for a finite panel.
 */
export function liftSlopeRatio(
  panel: AeroPanel,
  ref: AeroReference,
  perturbations: readonly { velocity: Vec3; avlForce: Vec3 }[],
): number {
  return normalForceRatio(
    panel,
    perturbations.map((p) => ({
      a: p.avlForce,
      b: panelForce(panel, THIN_AIRFOIL, p.velocity, ref).force,
    })),
  );
}

/** The part of a force perpendicular to the (unit) velocity: the lift, in any direction. */
export function perpendicular(force: Vec3, velocity: Vec3): Vec3 {
  return add(force, scale(velocity, -dot(force, velocity)));
}

/**
 * The factor on a panel's angle of attack from the other X's downwash and sidewash. AVL gives, at
 * small angles, the panel's normal force in the whole aircraft over that with its own component
 * alone: f (`normalForceRatio`); 1 - f is the share of the panel's angle the other X turns away,
 * ε = (1 - f)·α_s. The downwash follows the lift of the wing that makes it (Etkin and Reid, Dynamics
 * of Flight, 3rd ed., section 2.4: ε proportional to the wing's C_L), so beyond small angles it is
 * scaled by g, the other X's lift over its linear value (clamped to 0..1): it fades as that X stalls.
 * The factor is 1 - (1 - f)·g, where g counts only the components upstream of the panel's own (for
 * flow from behind, the tail X is upstream and the main X's wake misses it). f is measured in forward
 * flow and used for both directions: a named approximation, and a small one for the main X, whose f
 * (the tail X's upwash ahead of it) is close to 1.
 */
export function interferenceFactor(f: number, g: number): number {
  return 1 - (1 - f) * Math.min(1, Math.max(0, g));
}

/**
 * A panel's polar from its section's 2D polar and its slope ratio k, by Prandtl's lifting line
 * (Anderson, section 5.3): the section sees α_eff = α - α_i, and its force is tilted back by the
 * induced angle α_i. With the linear result c_l = 2π·α_eff = k·2π·α, α_i = c_l·(1/k - 1)/(2π): the
 * induced angle follows the section's lift, also where the polar is not linear. Each point
 * (α, c_l, c_d) becomes
 *   α_3D = α + α_i,  c_L = c_l·cos α_i - c_d·sin α_i,  c_D = c_d·cos α_i + c_l·sin α_i.
 * Points whose α_3D is not above the previous one are dropped (a lift dip steeper than the induced
 * angle can follow).
 */
export function panelPolar(polar2d: readonly PolarPoint[], k: number): PolarPoint[] {
  if (!(k > 0)) throw new Error(`panelPolar: the slope ratio must be positive, got ${k}`);
  const out: PolarPoint[] = [];
  for (const p of polar2d) {
    const ai = (p.cl * (1 / k - 1)) / (2 * Math.PI);
    const point = {
      alphaRad: p.alphaRad + ai,
      cl: p.cl * Math.cos(ai) - p.cd * Math.sin(ai),
      cd: p.cd * Math.cos(ai) + p.cl * Math.sin(ai),
    };
    const last = out[out.length - 1];
    if (last === undefined || point.alphaRad > last.alphaRad) out.push(point);
  }
  return out;
}

/**
 * The aspect ratio the post-stall model gets for a panel: the panel as one half of a wing,
 * AR = (2·b)² / (2·S) = 2·b²/S.
 */
export function panelAspectRatio(p: AeroPanel): number {
  const b = panelSpanM(p);
  return (2 * b * b) / panelAreaM2(p);
}

/**
 * Body-axis force coefficients to lift, drag and side force (wind axes). Stability axes are the body
 * axes turned by α about y, wind axes the stability axes turned by β about z (Stevens and Lewis,
 * section 2.3): X_s = cos α·X + sin α·Z, Z_s = -sin α·X + cos α·Z, X_w = cos β·X_s + sin β·Y,
 * Y_w = -sin β·X_s + cos β·Y; C_D = -X_w, C_Y = Y_w, C_L = -Z_s.
 */
export function windForces(
  force: Vec3,
  alphaRad: number,
  betaRad: number,
): { CL: number; CD: number; CY: number } {
  const [x, y, z] = force;
  const ca = Math.cos(alphaRad);
  const sa = Math.sin(alphaRad);
  const cb = Math.cos(betaRad);
  const sb = Math.sin(betaRad);
  const xs = ca * x + sa * z;
  const zs = -sa * x + ca * z;
  return { CL: -zs, CD: -(cb * xs + sb * y), CY: -sb * xs + cb * y };
}
