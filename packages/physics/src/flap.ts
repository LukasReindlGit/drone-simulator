// Flaps (#35): the lift and pitching moment a deflected flap adds to its wing panel, in the local
// flow at the panel including the propellers' slipstream, and the servo that moves it. No I/O.
// Body FRD, SI units, angles in radians. See docs/08-aerodynamics-and-mass.md, "Flaps".
import type { FlapActuator, Rotor, Vec3 } from "@drone-sim/design";
import { inducedVelocityMps } from "./aero.js";
import { interpolate } from "./curve.js";
import type { ForceSource } from "./forces.js";
import { add, cross, dot, norm, rotate, rotateInverse, scale, sub, ZERO3 } from "./math.js";

/**
 * The hinge's position in thin-airfoil theory's chord angle θ (x/c = (1 - cos θ)/2), for a flap
 * of chord fraction E: the hinge is at x/c = 1 - E, so cos θ_h = 2·E - 1.
 */
function hingeAngle(chordFraction: number): number {
  return Math.acos(Math.min(1, Math.max(-1, 2 * chordFraction - 1)));
}

/**
 * Flap effectiveness τ = dα₀/dδ: how much of a flap deflection δ acts like a change of the angle
 * of attack, from thin-airfoil theory for a plain flap of chord fraction E,
 * τ = 1 - (θ_h - sin θ_h)/π with cos θ_h = 2·E - 1. H. Glauert, "Theoretical relationships for an
 * aerofoil with hinged flap", ARC R&M 1095 (1927); also J. D. Anderson, Fundamentals of
 * Aerodynamics, the thin-airfoil theory of a cambered airfoil applied to a flapped one. The
 * section's lift then grows by ΔC_l = 2π·τ·δ. τ is 0 without a flap and 1 for an all-moving
 * surface.
 */
export function flapEffectiveness(chordFraction: number): number {
  const t = hingeAngle(chordFraction);
  return 1 - (t - Math.sin(t)) / Math.PI;
}

/**
 * The section's pitching moment about its quarter chord per radian of flap deflection, from the
 * same theory: with the camber line's slope -δ behind the hinge, the Fourier coefficients
 * A₁ = (2δ/π)·sin θ_h and A₂ = (δ/π)·sin 2θ_h give C_m,c/4 = (π/4)·(A₂ - A₁), so
 * dC_m,c/4/dδ = -½·sin θ_h·(1 - cos θ_h) (Glauert, R&M 1095; Anderson, Fundamentals of
 * Aerodynamics, C_m,c/4 = (π/4)(A₂ - A₁) of thin-airfoil theory). Negative: a flap down pitches
 * the section nose down.
 */
export function flapMomentSlope(chordFraction: number): number {
  const t = hingeAngle(chordFraction);
  return -0.5 * Math.sin(t) * (1 - Math.cos(t));
}

/**
 * Lift-curve slope of a finite wing of aspect ratio A, per radian: a = 2π·A / (2 + √(A² + 4)),
 * Helmbold's equation for an unswept wing in incompressible flow with the section slope 2π of
 * thin-airfoil theory (H. B. Helmbold, "Der unverwundene Ellipsenflügel als tragende
 * Wirbelfläche", Jahrbuch der deutschen Luftfahrtforschung 1942; the form in D. P. Raymer,
 * Aircraft Design: A Conceptual Approach, eq. 12.6, with β = η = 1 and no sweep). It tends to 2π
 * for a long wing and to πA/2 (slender-wing theory) for a very short one.
 */
export function liftSlopePerRad(aspectRatio: number): number {
  return (2 * Math.PI * aspectRatio) / (2 + Math.sqrt(aspectRatio * aspectRatio + 4));
}

/**
 * The panel's lift per radian of flap deflection, ΔC_L/δ = a·τ: the finite panel's slope times the
 * section's flap effectiveness. Named approximation (the method of USAF DATCOM for a full-span
 * plain flap, ΔC_L = ΔC_l·(C_Lα/C_lα), with its correction for the flap's chord ratio between
 * two and three dimensions taken as 1): the flap shifts the panel's zero-lift angle by τ·δ.
 */
export function flapLiftSlopePerRad(aspectRatio: number, chordFraction: number): number {
  return liftSlopePerRad(aspectRatio) * flapEffectiveness(chordFraction);
}

/**
 * The deflection a servo command asks for: linear on each side of neutral, -1 → the most negative
 * deflection, +1 → the most positive (the servo's end points set to the linkage's travel, as an
 * RC transmitter or the firmware's SERVOn_MIN/MAX do). The command is clamped to -1..1.
 */
export function commandedDeflectionRad(
  command: number,
  flap: Pick<FlapActuator, "minDeflectionRad" | "maxDeflectionRad">,
): number {
  const c = Math.min(1, Math.max(-1, command));
  return c >= 0 ? c * flap.maxDeflectionRad : -c * flap.minDeflectionRad;
}

/**
 * The servo over one step: it runs towards the commanded deflection at its rated speed and stops
 * there, δ₁ = δ₀ + clamp(δ_c - δ₀, -ω·Δt, ω·Δt). A rate limit is how a servo datasheet describes it
 * (time per 60° at no load). Named approximations: no load on the servo (the hinge moment does not
 * slow it), no acceleration phase and no dead band.
 */
export function servoStep(
  currentRad: number,
  targetRad: number,
  rateRadPerS: number,
  dtS: number,
): number {
  const most = rateRadPerS * dtS;
  return currentRad + Math.min(most, Math.max(-most, targetRad - currentRad));
}

/**
 * The flap source. For each flap at deflection δ (`flapsRad`, in model order):
 *
 *   ΔF = q̄S·a·τ·δ·n̂,   ΔM = q̄S·c̄·(dC_m/dδ)·δ·ĥ + r × ΔF,
 *
 * with n̂ = ĉ × ĥ the panel's lift direction for a positive deflection (the trailing edge moves
 * along ĥ × ĉ, the lift the other way), ĥ the hinge axis (root to tip), ĉ the chord axis (leading
 * to trailing edge), c̄ the panel's mean chord and r the force point from the CG. The dynamic
 * pressure times area q̄S = Σ ½ρ·V_c²·A over the panel's parts: the area in each rotor's
 * slipstream with the slipstream added to its velocity through the air (as for the wings' prop
 * wash, `aeroSource`: induced velocity from momentum theory times the slipstream ratio along the
 * thrust axis), and the rest of the panel in its own flow. V_c is the flow along the chord from
 * leading to trailing edge, -v·ĉ, and 0 when the air comes from behind.
 *
 * Named approximations: only the chordwise component of the flow counts (simple sweep theory),
 * the lift acts along the panel's normal rather than across the local flow (small angles of
 * attack), the increment is the same at every angle of attack (linear theory, no stall of the
 * flap), the section's pitching moment applies to the whole panel unchanged, the washed parts'
 * forces act at the panel's force point, and where two slipstreams overlap the panel's own flow
 * is taken as zero rather than negative.
 */
export function flapSource(
  flaps: readonly FlapActuator[],
  rotors: readonly Rotor[],
  cgBody: Vec3,
): ForceSource {
  const prepared = flaps.map((f) => {
    const washed = f.washed.map((w) => {
      const rotor = rotors[w.rotor];
      if (rotor === undefined || rotor.propDiameterM === undefined) {
        throw new RangeError(`flaps: rotor ${w.rotor} has no propeller`);
      }
      const radius = rotor.propDiameterM / 2;
      return {
        ...w,
        rotor,
        index: w.rotor,
        discAreaM2: Math.PI * radius * radius,
        rotorArm: sub(rotor.positionBody, cgBody),
      };
    });
    const washedArea = washed.reduce((sum, w) => sum + w.areaM2, 0);
    const n = cross(f.chordAxisBody, f.hingeAxisBody);
    return {
      flap: f,
      washed,
      freeAreaM2: Math.max(0, f.panelAreaM2 - washedArea),
      arm: sub(f.forcePointBody, cgBody),
      liftAxis: scale(n, 1 / norm(n)),
      liftPerRad: flapLiftSlopePerRad(f.aspectRatio, f.chordFraction),
      momentPerRad: flapMomentSlope(f.chordFraction),
    };
  });
  return {
    name: "flaps",
    wrench: (state, motorCommands, env, flapsRad = []) => {
      const q = state.attitudeNedFrd;
      const omega = state.angularRateFrd;
      const rho = env.airDensityKgPerM3;
      const vCg = rotateInverse(q, state.velocityNed);
      const velocityAt = (arm: Vec3) => add(vCg, cross(omega, arm));
      let force: Vec3 = ZERO3;
      let moment: Vec3 = ZERO3;
      prepared.forEach((p, i) => {
        const delta = flapsRad[i] ?? 0;
        if (delta === 0) return;
        const chord = p.flap.chordAxisBody;
        const v = velocityAt(p.arm);
        const chordwise = (vel: Vec3) => Math.max(0, -dot(vel, chord));
        let v2A = chordwise(v) ** 2 * p.freeAreaM2;
        for (const w of p.washed) {
          const thrustN = interpolate(w.rotor.thrustCurveN, motorCommands[w.index] ?? 0);
          const axis = w.rotor.thrustAxisBody;
          const vRotor = velocityAt(w.rotorArm);
          const axial = dot(vRotor, axis);
          const edgewise = norm(sub(vRotor, scale(axis, axial)));
          const vi = inducedVelocityMps(thrustN, w.discAreaM2, rho, axial, edgewise);
          const vLocal = add(v, scale(axis, vi * w.velocityRatio));
          v2A += chordwise(vLocal) ** 2 * w.areaM2;
        }
        const qS = 0.5 * rho * v2A;
        const dF = scale(p.liftAxis, qS * p.liftPerRad * delta);
        const dM = scale(p.flap.hingeAxisBody, qS * p.flap.panelChordM * p.momentPerRad * delta);
        force = add(force, dF);
        moment = add(moment, add(dM, cross(p.arm, dF)));
      });
      return { forceNed: rotate(q, force), momentFrd: moment };
    },
  };
}
