// Flaps as actuators (#35): a servo part mounted in a flap slot of the skeleton makes that flap
// move. This turns the flap, its wing panel and the servo into the numbers physics needs
// (`FlapActuator`): the panel's geometry, the flap's chord fraction and travel, the servo's speed
// and the panel's area in each propeller's slipstream. Geometry only; the force is physics'
// (physics/src/flap.ts). Pure, no I/O. Body FRD from the nose datum, SI units.
import { AircraftFileError } from "@drone-sim/aircraft";
import { washedAreas, wingAreaM2 } from "./prop-wash.js";
import type { FlapActuator, Rotor, Vec3 } from "./sim-model.js";
import type { LoadedAircraft, Wing } from "./templates.js";

const DEG = Math.PI / 180;

const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const scale = (a: Vec3, s: number): Vec3 => [a[0] * s, a[1] * s, a[2] * s];
const dot = (a: Vec3, b: Vec3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const norm = (a: Vec3) => Math.sqrt(dot(a, a));
const unit = (a: Vec3): Vec3 => scale(a, 1 / norm(a));
const lerp = (a: Vec3, b: Vec3, t: number): Vec3 => add(a, scale(sub(b, a), t));

/** The geometry of a wing panel that `FlapActuator` carries. */
export interface PanelGeometry {
  chordAxisBody: Vec3;
  forcePointBody: Vec3;
  panelAreaM2: number;
  panelChordM: number;
  aspectRatio: number;
}

/**
 * A wing panel's planform numbers.
 * - Chord axis: the mean of the root and tip chords' directions, leading to trailing edge.
 * - Span b: the distance from the root's to the tip's mid-chord point, across the chord axis
 *   (for a swept panel the sweep does not add span).
 * - Area S: `wingAreaM2`; mean chord S/b.
 * - Effective aspect ratio 2·b²/S: the panel sits on the fuselage, which is taken as a reflection
 *   plane, so it works like a wing of twice its span and area (the image method for a wall in
 *   potential flow; named approximation: the round body is not a flat wall and the other panels'
 *   interference is left out).
 * - Force point: the quarter chord at the spanwise station of the area centroid of a trapezoid,
 *   η = (c_r + 2·c_t) / (3·(c_r + c_t)) from the root (the centroid of a trapezoid, Meriam and
 *   Kraige, Statics, the table of centroids of plane figures), where thin-airfoil theory puts
 *   the lift of each section.
 */
export function panelGeometry(w: Wing): PanelGeometry {
  const rootChord = sub(w.rootTrailingEdge, w.rootLeadingEdge);
  const tipChord = sub(w.tipTrailingEdge, w.tipLeadingEdge);
  const chordAxisBody = unit(add(unit(rootChord), unit(tipChord)));
  const mid = sub(
    add(w.tipLeadingEdge, w.tipTrailingEdge),
    add(w.rootLeadingEdge, w.rootTrailingEdge),
  );
  const spanVector = scale(mid, 0.5);
  const span = norm(sub(spanVector, scale(chordAxisBody, dot(spanVector, chordAxisBody))));
  const panelAreaM2 = wingAreaM2([w]);
  const cr = norm(rootChord);
  const ct = norm(tipChord);
  const eta = (cr + 2 * ct) / (3 * (cr + ct));
  const le = lerp(w.rootLeadingEdge, w.tipLeadingEdge, eta);
  const te = lerp(w.rootTrailingEdge, w.tipTrailingEdge, eta);
  return {
    chordAxisBody,
    forcePointBody: lerp(le, te, 0.25),
    panelAreaM2,
    panelChordM: panelAreaM2 / span,
    aspectRatio: (2 * span * span) / panelAreaM2,
  };
}

/**
 * The flaps that have a servo, in the order of the skeleton's flaps. The servo's speed (time per
 * 60°) gives the rate; the mount's `deflection_deg` the travel. `rotors` are the model's, for the
 * slipstream over each panel. Throws `AircraftFileError` if a flap's wing is missing.
 */
export function flapActuators(loaded: LoadedAircraft, rotors: readonly Rotor[]): FlapActuator[] {
  const { aircraft, skeleton } = loaded;
  const out: FlapActuator[] = [];
  for (const flap of skeleton.flaps ?? []) {
    const slot = skeleton.slots.find((s) => s.kind === "flap" && s.flapId === flap.id);
    const mount = aircraft.mounts.find((m) => slot !== undefined && m.slot === slot.id);
    const part = mount === undefined ? undefined : aircraft.parts[mount.part];
    if (mount?.deflection_deg === undefined || part?.kind !== "servo") continue;
    const wing = skeleton.wings.find((w) => w.id === flap.wingId);
    if (wing === undefined) {
      throw new AircraftFileError([
        { path: "skeleton", message: `flap "${flap.id}" has no wing "${flap.wingId}"` },
      ]);
    }
    const [min, max] = mount.deflection_deg;
    out.push({
      actuatorId: flap.actuatorId,
      hingeAxisBody: unit(sub(flap.tipLeadingEdge, flap.rootLeadingEdge)),
      ...panelGeometry(wing),
      chordFraction: flap.chordFraction,
      minDeflectionRad: min * DEG,
      maxDeflectionRad: max * DEG,
      rateRadPerS: (60 * DEG) / part.speed_s_per_60deg,
      washed: washedAreas([wing], rotors),
    });
  }
  return out;
}
