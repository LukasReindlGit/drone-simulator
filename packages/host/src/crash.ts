// Crash detection from the truth state (docs/07-architecture.md section 8, "Crash").
import type { SimModel } from "@drone-sim/design";
import {
  type ActuatorCommands,
  type ActuatorId,
  add,
  cross,
  type Quat,
  rotate,
  sub,
  type TruthState,
} from "@drone-sim/physics";

/**
 * When a contact point touching the ground is a crash: it is on or below the ground and sinks
 * faster than the threshold for its kind, m/s. The architecture's proposal (section 13, owner
 * question 3), not decided yet, hence configurable: a `structure` point touching the ground at all
 * (`-Infinity`: any sink rate), or a `gear` point hitting it faster than 1.5 m/s.
 */
export interface CrashThresholds {
  gearImpactMps: number;
  structureImpactMps: number;
}

export const DEFAULT_CRASH_THRESHOLDS: Readonly<CrashThresholds> = {
  gearImpactMps: 1.5,
  structureImpactMps: Number.NEGATIVE_INFINITY,
};

/** The proposed gear threshold, m/s. Same as `DEFAULT_CRASH_THRESHOLDS.gearImpactMps`. */
export const CRASH_GEAR_SPEED_MPS = DEFAULT_CRASH_THRESHOLDS.gearImpactMps;

export interface ContactReport {
  index: number;
  kind: "gear" | "structure";
  /** Height of the point above the ground (NED down = 0), m. Negative: pressed into the ground. */
  heightM: number;
  /** Downward speed of the point (NED +z), m/s. */
  sinkRateMps: number;
}

/** A crash and what explains it (section 8): which contact, how fast, attitude, motor saturation. */
export interface CrashEvent {
  timeS: number;
  contactIndex: number;
  contactKind: "gear" | "structure";
  /** Downward speed of the contact point when it touched, m/s. */
  impactSpeedMps: number;
  /** Rotates FRD into NED, scalar first. */
  attitudeNedFrd: Quat;
  /** Motors commanded to full (1) or off (0) at the moment of the crash: the mixer had no margin left. */
  motorsAtFull: ActuatorId[];
  motorsOff: ActuatorId[];
  /** One sentence for the log and the UI. */
  reason: string;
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
 * The first contact point that makes this state a crash, or undefined. `actuators` are the
 * commands of the step that led here, for the saturation report.
 *
 * `previous` is the state before that step. The contact force already acts within the step in
 * which a point touches down, so the state after it understates the touchdown speed (a 6.3 m/s
 * drop reads 4.3 m/s after one 2.5 ms step on the X-wing's gear). For a point that was above the
 * ground in `previous`, the impact speed is the larger of its sink rates before and after the step:
 * before it, nothing but the approach had acted on it.
 */
export function detectCrash(
  model: SimModel,
  truth: TruthState,
  actuators: ActuatorCommands,
  thresholds: Readonly<CrashThresholds> = DEFAULT_CRASH_THRESHOLDS,
  previous?: TruthState,
): CrashEvent | undefined {
  const before = previous === undefined ? undefined : contactReports(model, previous);
  for (const c of contactReports(model, truth)) {
    if (c.heightM > 0) continue;
    const approach = before?.[c.index];
    const impactSpeedMps =
      approach !== undefined && approach.heightM > 0
        ? Math.max(c.sinkRateMps, approach.sinkRateMps)
        : c.sinkRateMps;
    const limit = c.kind === "gear" ? thresholds.gearImpactMps : thresholds.structureImpactMps;
    if (!(impactSpeedMps > limit)) continue;
    const t = truth.timeS.toFixed(3);
    const motors = model.rotors.map((r) => r.actuatorId);
    const motorsAtFull = motors.filter((id) => (actuators[id] ?? 0) >= 1);
    const motorsOff = motors.filter((id) => (actuators[id] ?? 0) <= 0);
    return {
      timeS: truth.timeS,
      contactIndex: c.index,
      contactKind: c.kind,
      impactSpeedMps,
      attitudeNedFrd: truth.attitudeNedFrd,
      motorsAtFull,
      motorsOff,
      reason:
        c.kind === "structure"
          ? `structure contact ${c.index} touched the ground at t=${t} s`
          : `gear contact ${c.index} hit the ground at ${impactSpeedMps.toFixed(2)} m/s at t=${t} s`,
    };
  }
  return undefined;
}

/** Why this state is a crash under the default thresholds, or undefined. */
export function crashReason(model: SimModel, truth: TruthState): string | undefined {
  return detectCrash(model, truth, {})?.reason;
}
