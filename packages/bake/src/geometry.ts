// The aero bake's input: the lifting surfaces of a skeleton as straight tapered panels, with the
// reference values the coefficients are normalised by. Pure, no I/O. Body frame FRD from the nose
// datum, SI units. See docs/08-aerodynamics-and-mass.md.
import type { Skeleton, Vec3, Wing } from "@drone-sim/design";

/**
 * The airfoil every panel gets until the aircraft file has a field for it: a named placeholder,
 * not a design choice. Symmetric, because an X-wing tailsitter flies its panels in both directions
 * of incidence. In XFOIL's own notation, so XFOIL generates the coordinates itself.
 */
export const PLACEHOLDER_AIRFOIL = "NACA 0012";

/** One straight tapered lifting panel, from its root section to its tip section. */
export interface AeroPanel {
  /** As `Wing.id`, e.g. `wing_1`, `tail_3`. */
  id: string;
  /** `main` for the main X, `tail` for the tail X: the part of the aircraft it belongs to. */
  component: string;
  rootLeadingEdge: Vec3;
  rootChordM: number;
  tipLeadingEdge: Vec3;
  tipChordM: number;
  /** Airfoil name in XFOIL's notation, e.g. `NACA 0012`. */
  airfoil: string;
}

/** What the coefficients are normalised by: F = q·S·C, M = q·S·l·C with l = b or c. */
export interface AeroReference {
  /** Moments are taken about this fixed point, m, FRD from the nose datum. */
  pointBody: Vec3;
  /** m². */
  areaM2: number;
  /** For the pitching moment, m. */
  chordM: number;
  /** For the rolling and yawing moments, m. */
  spanM: number;
}

/** A round body along body x, as `Fuselage` of the skeleton. */
export interface AeroBody {
  noseBody: Vec3;
  tailBody: Vec3;
  diameterM: number;
}

export interface AeroGeometry {
  panels: readonly AeroPanel[];
  /** Left out for skeletons without a fuselage of their own. */
  body?: AeroBody;
  reference: AeroReference;
}

const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const norm = (a: Vec3) => Math.hypot(a[0], a[1], a[2]);
const lerp = (a: Vec3, b: Vec3, t: number): Vec3 => [
  a[0] + (b[0] - a[0]) * t,
  a[1] + (b[1] - a[1]) * t,
  a[2] + (b[2] - a[2]) * t,
];

/**
 * Span of a panel: the distance from the root leading edge to the tip leading edge, measured
 * perpendicular to body x (the panels' sections lie in planes of constant span position, with their
 * chords along body x).
 */
export function panelSpanM(p: AeroPanel): number {
  const d = sub(p.tipLeadingEdge, p.rootLeadingEdge);
  return Math.hypot(d[1], d[2]);
}

/** Planform area of a trapezoid: S = b·(c_r + c_t)/2. */
export function panelAreaM2(p: AeroPanel): number {
  return (panelSpanM(p) * (p.rootChordM + p.tipChordM)) / 2;
}

/**
 * Mean aerodynamic chord of a trapezoid and where it sits: c̄ = 2/3·c_r·(1 + λ + λ²)/(1 + λ) at the
 * span fraction η = (1 + 2λ)/(3·(1 + λ)), λ = c_t/c_r. Source: Raymer, Aircraft Design: A
 * Conceptual Approach, 6th ed., fig. 7.3. Returns the chord and its leading edge.
 */
export function panelMac(p: AeroPanel): { chordM: number; leadingEdge: Vec3 } {
  const taper = p.tipChordM / p.rootChordM;
  const chordM = ((2 / 3) * p.rootChordM * (1 + taper + taper * taper)) / (1 + taper);
  const eta = (1 + 2 * taper) / (3 * (1 + taper));
  return { chordM, leadingEdge: lerp(p.rootLeadingEdge, p.tipLeadingEdge, eta) };
}

function panelFromWing(w: Wing, component: string, airfoil: string): AeroPanel {
  return {
    id: w.id,
    component,
    rootLeadingEdge: w.rootLeadingEdge,
    rootChordM: norm(sub(w.rootLeadingEdge, w.rootTrailingEdge)),
    tipLeadingEdge: w.tipLeadingEdge,
    tipChordM: norm(sub(w.tipLeadingEdge, w.tipTrailingEdge)),
    airfoil,
  };
}

/**
 * The aero geometry of a skeleton. Every wing is a panel; ids starting with `tail_` belong to the
 * `tail` component, all others to `main`. Reference values (a convention, stored with the tables):
 * S = the exposed area of all main panels; c = their area-weighted mean aerodynamic chord; b = twice
 * the largest distance of a main panel's tip from the centreline; the reference point is on the
 * centreline at the quarter point of that chord, at the area-weighted x of the panels' MAC leading
 * edges. It depends only on the skeleton, so moving the CG never changes it. The skeleton's fuselage,
 * if it has one, becomes the body.
 */
export function aeroGeometry(skeleton: Skeleton, airfoil = PLACEHOLDER_AIRFOIL): AeroGeometry {
  const panels = skeleton.wings.map((w) =>
    panelFromWing(w, w.id.startsWith("tail_") ? "tail" : "main", airfoil),
  );
  const main = panels.filter((p) => p.component === "main");
  if (main.length === 0) throw new Error("aeroGeometry: the skeleton has no main wing");
  let area = 0;
  let chordArea = 0;
  let xArea = 0;
  let halfSpan = 0;
  for (const p of main) {
    const s = panelAreaM2(p);
    const mac = panelMac(p);
    area += s;
    chordArea += mac.chordM * s;
    xArea += mac.leadingEdge[0] * s;
    halfSpan = Math.max(halfSpan, Math.hypot(p.tipLeadingEdge[1], p.tipLeadingEdge[2]));
  }
  const chordM = chordArea / area;
  const f = skeleton.fuselage;
  return {
    panels,
    ...(f && { body: { noseBody: f.noseBody, tailBody: f.tailBody, diameterM: f.diameterM } }),
    reference: {
      pointBody: [xArea / area - chordM / 4, 0, 0],
      areaM2: area,
      chordM,
      spanM: 2 * halfSpan,
    },
  };
}
