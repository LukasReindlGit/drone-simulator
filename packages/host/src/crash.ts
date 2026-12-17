// Crash detection from the truth state (docs/07-architecture.md section 8, "Crash").
import type { SimModel } from "@drone-sim/design";
import { add, cross, rotate, sub, type TruthState } from "@drone-sim/physics";

/**
 * A gear contact touching down faster than this is a crash, m/s. The architecture's proposal
 * (section 13, owner question 3), not decided yet.
 */
export const CRASH_GEAR_SPEED_MPS = 1.5;

export interface ContactReport {
  index: number;
  kind: "gear" | "structure";
  /** Height of the point above the ground (NED down = 0), m. Negative: pressed into the ground. */
  heightM: number;
  /** Downward speed of the point (NED +z), m/s. */
  sinkRateMps: number;
}

/** Where each contact point of the model is, from the rigid-body kinematics: p = x + R·r, v = v + R·(ω × r). */
export function contactReports(model: SimModel, truth: TruthState): ContactReport[] {
  const q = truth.attitudeNedFrd;
  return model.contacts.map((c, index) => {
    const arm = sub(c.positionBody, model.cgBody);
    const p = add(truth.positionNed, rotate(q, arm));
    const v = add(truth.velocityNed, rotate(q, cross(truth.angularRateFrd, arm)));
    return { index, kind: c.kind, heightM: -p[2], sinkRateMps: v[2] };
  });
}

/**
 * Why this state is a crash, or undefined: a structure point touches the ground, or a gear point
 * touches it while sinking faster than `CRASH_GEAR_SPEED_MPS`.
 */
export function crashReason(model: SimModel, truth: TruthState): string | undefined {
  for (const c of contactReports(model, truth)) {
    if (c.heightM > 0) continue;
    if (c.kind === "structure") {
      return `structure contact ${c.index} touched the ground at t=${truth.timeS.toFixed(3)} s`;
    }
    if (c.sinkRateMps > CRASH_GEAR_SPEED_MPS) {
      return `gear contact ${c.index} hit the ground at ${c.sinkRateMps.toFixed(2)} m/s at t=${truth.timeS.toFixed(3)} s`;
    }
  }
  return undefined;
}
