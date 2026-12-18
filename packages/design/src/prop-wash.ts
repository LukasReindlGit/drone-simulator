// Where the propellers blow over the wings (#15): for every rotor, the part of the wing panels that
// lies in its slipstream, with the centroid and the distance behind the disc. Worked out once when
// the SimModel is compiled; the physics scales the wash with the thrust at every step. Pure, no I/O.
// Body FRD from the nose datum, SI units. See docs/08-aerodynamics-and-mass.md, "Prop wash".
import type { Rotor, Vec3, WashedArea } from "./sim-model.js";
import type { Wing } from "./templates.js";

const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const scale = (a: Vec3, s: number): Vec3 => [a[0] * s, a[1] * s, a[2] * s];
const dot = (a: Vec3, b: Vec3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a: Vec3, b: Vec3): Vec3 => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const norm = (a: Vec3) => Math.sqrt(dot(a, a));
const lerp = (a: Vec3, b: Vec3, t: number): Vec3 => add(a, scale(sub(b, a), t));

/**
 * Axial velocity in the slipstream of an actuator disc of radius R, a distance x behind it, over
 * the induced velocity at the disc: w(x)/vᵢ = 1 + x/√(x² + R²). This is the axial velocity on the
 * axis of a semi-infinite cylindrical vortex sheet of constant strength, the vortex model of a
 * uniformly loaded disc: E. Branlard and M. Gaunaa, "Cylindrical vortex wake model: right
 * cylinder", Wind Energy 18 (2015) 1973-1987, eq. for the axial velocity on the axis. It is 1 at
 * the disc and 2 far behind, as momentum theory says (Glauert). Named approximation: the value on
 * the axis is used across the whole slipstream.
 */
export function slipstreamVelocityRatio(distanceM: number, radiusM: number): number {
  if (distanceM <= 0) return 1;
  return 1 + distanceM / Math.hypot(distanceM, radiusM);
}

/**
 * Radius of the slipstream a distance x behind a disc of radius R, with no flow from outside (a
 * hovering propeller): continuity, π·R_s²·w(x) = π·R²·vᵢ, so R_s = R/√(w(x)/vᵢ). R/√2 far behind,
 * as momentum theory says. Named approximation: the slipstream's shape is that of a static
 * propeller whatever the thrust and the airspeed, and it stays along the thrust axis (a cross flow
 * does not bend it away).
 */
export function slipstreamRadiusM(distanceM: number, radiusM: number): number {
  return radiusM / Math.sqrt(slipstreamVelocityRatio(distanceM, radiusM));
}

/**
 * Cells per propeller radius when a wing is cut into small cells for the test whether each lies in
 * the slipstream. The area is then exact to about one cell along the slipstream's edge, i.e. to
 * about 1 % of the washed area (a numerical tolerance, checked against hand calculations in the
 * tests).
 */
const CELLS_PER_RADIUS = 100;

interface Cell {
  centre: Vec3;
  areaM2: number;
}

/**
 * A wing as a bilinear surface P(s, t) between its leading and trailing edges, cut into cells
 * no larger than `sizeM` along span and chord: the centre and the area |∂P/∂s × ∂P/∂t|·Δs·Δt of
 * each (midpoint rule, exact for a flat trapezoid, whose Jacobian is linear in s and t).
 */
function cells(w: Wing, sizeM: number): Cell[] {
  const span = Math.max(
    norm(sub(w.tipLeadingEdge, w.rootLeadingEdge)),
    norm(sub(w.tipTrailingEdge, w.rootTrailingEdge)),
  );
  const chord = Math.max(
    norm(sub(w.rootTrailingEdge, w.rootLeadingEdge)),
    norm(sub(w.tipTrailingEdge, w.tipLeadingEdge)),
  );
  const ns = Math.max(1, Math.ceil(span / sizeM));
  const nt = Math.max(1, Math.ceil(chord / sizeM));
  const out: Cell[] = [];
  for (let i = 0; i < ns; i++) {
    const s = (i + 0.5) / ns;
    const le = lerp(w.rootLeadingEdge, w.tipLeadingEdge, s);
    const te = lerp(w.rootTrailingEdge, w.tipTrailingEdge, s);
    const dChord = sub(te, le);
    for (let j = 0; j < nt; j++) {
      const t = (j + 0.5) / nt;
      const dSpan = lerp(
        sub(w.tipLeadingEdge, w.rootLeadingEdge),
        sub(w.tipTrailingEdge, w.rootTrailingEdge),
        t,
      );
      out.push({
        centre: lerp(le, te, t),
        areaM2: norm(cross(dSpan, dChord)) / (ns * nt),
      });
    }
  }
  return out;
}

/** Planform area of the wings, m²: each a bilinear surface between its four corners. */
export function wingAreaM2(wings: readonly Wing[]): number {
  return wings.reduce((sum, w) => {
    // Diagonals of a flat quadrilateral: area = |d₁ × d₂|/2.
    const d1 = sub(w.tipTrailingEdge, w.rootLeadingEdge);
    const d2 = sub(w.tipLeadingEdge, w.rootTrailingEdge);
    return sum + norm(cross(d1, d2)) / 2;
  }, 0);
}

/**
 * For each rotor with a propeller diameter, the wing area inside its slipstream: a point lies in it
 * when it is a distance x > 0 behind the disc along the thrust axis and closer than
 * `slipstreamRadiusM(x, R)` to the axis. The wash blows against the thrust, so "behind" is along
 * -thrust axis. Rotors that wash no wing are left out.
 */
export function washedAreas(wings: readonly Wing[], rotors: readonly Rotor[]): WashedArea[] {
  const out: WashedArea[] = [];
  rotors.forEach((rotor, index) => {
    const d = rotor.propDiameterM;
    if (d === undefined || !(d > 0)) return;
    const radius = d / 2;
    const axis = rotor.thrustAxisBody;
    let area = 0;
    let moment: Vec3 = [0, 0, 0];
    let distance = 0;
    for (const w of wings) {
      for (const c of cells(w, radius / CELLS_PER_RADIUS)) {
        const r = sub(c.centre, rotor.positionBody);
        const behind = -dot(r, axis);
        if (behind <= 0) continue;
        const off = norm(add(r, scale(axis, behind)));
        if (off > slipstreamRadiusM(behind, radius)) continue;
        area += c.areaM2;
        moment = add(moment, scale(c.centre, c.areaM2));
        distance += behind * c.areaM2;
      }
    }
    if (area === 0) return;
    const distanceM = distance / area;
    out.push({
      rotor: index,
      areaM2: area,
      centroidBody: scale(moment, 1 / area),
      distanceM,
      velocityRatio: slipstreamVelocityRatio(distanceM, radius),
    });
  });
  return out;
}
