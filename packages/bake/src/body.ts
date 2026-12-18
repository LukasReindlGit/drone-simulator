// The quick bake's body model: a round fuselage, at any angle to the flow. Pure, no I/O. A named,
// sourced approximation; the full (CFD) bake supersedes it. See docs/08, "Quick bake".
//
// Normal force: Allen and Perkins, "A study of effects of viscosity on flow over slender inclined
// bodies of revolution", NACA Report 1048, 1951: the slender-body potential term plus the viscous
// crossflow term,
//   C_N = (S_b/S)·sin 2α·cos(α/2) + η·c_dc·(A_p/S)·sin²α,
// with S_b the base (here: cross-section) area, A_p the planform area l·d, c_dc the drag coefficient
// of the infinite circular cylinder in crossflow and η the ratio of a finite cylinder's drag to the
// infinite one's. The potential term acts where the cross-section grows (slender-body theory: the
// local normal force is proportional to dS/dx); for a cylinder that is its leading end. The crossflow
// term acts at the centroid of the planform.
//
// Axial force: turbulent flat-plate skin friction with the fuselage form factor, Raymer, Aircraft
// Design: A Conceptual Approach, 6th ed., chapter 12 ("Parasite drag"):
//   C_f = 0.455 / (log10 Re)^2.58,  FF = 1 + 60/f³ + f/400 (f = l/d),  C_A0 = C_f·FF·S_wet/S,
// on the axial component of the flow: C_A = C_A0·cos α·|cos α| (named approximation: friction
// follows the axial dynamic pressure).
//
// Flow from the tail (α > 90°): the cylinder is the same from either end, so it is the forward case
// at 180° - α with the tail as the leading end (named approximation; a real nose and tail differ).
import type { Vec3 } from "@drone-sim/design";
import type { AeroBody, AeroReference } from "./geometry.js";
import { add, cross, dot, type ForceMoment, scale } from "./strips.js";

/** Kinematic viscosity of air, ISA sea level: μ/ρ = 1.7894e-5 / 1.225 (U.S. Standard Atmosphere 1976). */
export const AIR_KINEMATIC_VISCOSITY = 1.7894e-5 / 1.225;

/**
 * Drag coefficient of an infinitely long circular cylinder in crossflow at subcritical Reynolds
 * numbers (about 10⁴ to 2·10⁵): 1.2 (Hoerner, Fluid-Dynamic Drag, 1965, chapter 3). At 25 m/s the
 * 12 cm body is at 2·10⁵, the upper end of that range.
 */
export const CYLINDER_CROSSFLOW_CD = 1.2;

/**
 * η: drag of a finite circular cylinder in crossflow over the infinite one's, by length over
 * diameter, Re 10⁴ to 10⁵ (Wieselsberger's measurements, as tabulated in White, Fluid Mechanics,
 * table 7.3). Interpolated linearly, held at the ends; 1 for an infinite cylinder.
 */
export const FINITE_CYLINDER_ETA: readonly (readonly [number, number])[] = [
  [1, 0.63],
  [2, 0.68],
  [5, 0.74],
  [10, 0.82],
  [20, 0.91],
  [40, 0.98],
];

export function finiteCylinderEta(lengthOverDiameter: number): number {
  const t = FINITE_CYLINDER_ETA;
  const first = t[0] as readonly [number, number];
  const last = t[t.length - 1] as readonly [number, number];
  if (lengthOverDiameter <= first[0]) return first[1];
  if (lengthOverDiameter >= last[0]) return last[1];
  let i = 1;
  while ((t[i] as readonly [number, number])[0] < lengthOverDiameter) i++;
  const [x0, y0] = t[i - 1] as readonly [number, number];
  const [x1, y1] = t[i] as readonly [number, number];
  return y0 + ((y1 - y0) * (lengthOverDiameter - x0)) / (x1 - x0);
}

/** Turbulent flat-plate skin friction, Raymer chapter 12: 0.455 / (log10 Re)^2.58. */
export function turbulentSkinFriction(reynolds: number): number {
  return 0.455 / Math.log10(reynolds) ** 2.58;
}

/** Raymer's fuselage form factor, 1 + 60/f³ + f/400. */
export function fuselageFormFactor(fineness: number): number {
  return 1 + 60 / fineness ** 3 + fineness / 400;
}

/** Allen and Perkins' normal-force terms at the angle α between axis and flow (0..π/2), on S. */
export function bodyNormalForce(
  body: AeroBody,
  areaM2: number,
  alphaRad: number,
): { potential: number; crossflow: number } {
  const len = Math.hypot(...sub(body.noseBody, body.tailBody));
  const d = body.diameterM;
  const base = (Math.PI * d * d) / 4;
  const s = Math.sin(alphaRad);
  return {
    potential: (base / areaM2) * Math.sin(2 * alphaRad) * Math.cos(alphaRad / 2),
    crossflow: (finiteCylinderEta(len / d) * CYLINDER_CROSSFLOW_CD * len * d * s * s) / areaM2,
  };
}

/** The zero-angle axial force coefficient on S at airspeed V (Raymer, see the top of this file). */
export function bodyAxialForce0(body: AeroBody, areaM2: number, airspeedMps: number): number {
  const len = Math.hypot(...sub(body.noseBody, body.tailBody));
  const d = body.diameterM;
  const re = (airspeedMps * len) / AIR_KINEMATIC_VISCOSITY;
  const wetted = Math.PI * d * len;
  return (turbulentSkinFriction(re) * fuselageFormFactor(len / d) * wetted) / areaM2;
}

function sub(a: Vec3, b: Vec3): Vec3 {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

/**
 * The body's force and moment about the reference point for the velocity direction `velocity`
 * (unit, body FRD) at airspeed V. The axis runs from tail to nose; α_t is the angle between it and
 * the velocity. The normal force points against the velocity's crossflow part.
 */
export function bodyForce(
  body: AeroBody,
  ref: AeroReference,
  velocity: Vec3,
  airspeedMps: number,
): ForceMoment {
  const axisVec = sub(body.noseBody, body.tailBody);
  const len = Math.hypot(...axisVec);
  const axis = scale(axisVec, 1 / len);
  const u = dot(velocity, axis);
  const crossPart = sub(velocity, scale(axis, u));
  const crossSpeed = Math.hypot(...crossPart);
  const reversed = u < 0;
  // Angle to the axis seen from the leading end, 0..π/2.
  const alpha = Math.atan2(crossSpeed, Math.abs(u));
  const leading = reversed ? body.tailBody : body.noseBody;
  const centroid = scale(add(body.noseBody, body.tailBody), 0.5);

  const axialForce = scale(axis, -bodyAxialForce0(body, ref.areaM2, airspeedMps) * u * Math.abs(u));
  let force = axialForce;
  let moment = cross(sub(centroid, ref.pointBody), axialForce);
  if (crossSpeed > 1e-12) {
    const normalDir = scale(crossPart, -1 / crossSpeed);
    const { potential, crossflow } = bodyNormalForce(body, ref.areaM2, alpha);
    const fp = scale(normalDir, potential);
    const fc = scale(normalDir, crossflow);
    force = add(force, add(fp, fc));
    moment = add(
      moment,
      add(cross(sub(leading, ref.pointBody), fp), cross(sub(centroid, ref.pointBody), fc)),
    );
  }
  return { force, moment };
}
