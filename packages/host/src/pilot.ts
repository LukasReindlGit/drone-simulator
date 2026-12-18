// Pilot sources (docs/07-architecture.md section 3): where the pilot input of each frame comes from.
// A gamepad over the WebSocket later (#11); a script for headless tests now.
import { NEUTRAL_PILOT, type PilotInput } from "@drone-sim/protocol";

export interface PilotSource {
  /** The pilot input in force at simulation time `simTimeS`. Called once per frame, in order. */
  latest(simTimeS: number): PilotInput;
}

export type HoverPhase =
  | "wait"
  | "arm"
  | "climb"
  | "hover"
  | "checks"
  | "descend"
  | "landed"
  | "disarmed";

/**
 * One stick check: hold `stick` on `axis` for `holdS`, then the opposite for `holdS` (so the
 * aircraft ends up roughly where it started), then centre it for `settleS`.
 */
export interface StickCheck {
  axis: "roll" | "pitch" | "yaw";
  stick: number;
  holdS: number;
  settleS: number;
}

/** Which part of a stick check is running. */
export type CheckPart = "out" | "back" | "settle";

export interface HoverScriptOptions {
  /**
   * What the pilot sees: how high the aircraft is above where it stood before take-off, m. The
   * script flies by eye like a pilot would; the firmware only ever gets sticks.
   */
  heightM: () => number;
  /** When to flip the arm switch first, s of simulation time. */
  armAtS: number;
  /**
   * What the pilot sees: whether the propellers spin. If given and they are still for `SETTLE_S`
   * after the arm switch went up (the firmware refused to arm), the pilot flips the switch down
   * for `SETTLE_S` and tries again, as a pilot would. Without it the script assumes arming worked.
   */
  propsSpinning?: () => boolean;
  /** Climb to this height, m. Default 3. */
  targetHeightM?: number;
  /** Hold the height for this long once reached, s. Default 10. */
  hoverS?: number;
  /** Throttle stick while climbing; 0.5 holds the height in an altitude-holding mode. Default 0.75. */
  climbThrottle?: number;
  /** Throttle stick while descending. Default 0.35. */
  descentThrottle?: number;
  /** Stick checks flown one after the other between the hover and the descent. Default none. */
  checks?: readonly StickCheck[];
}

/** Below this height the aircraft counts as down, m. */
const ON_GROUND_M = 0.05;
/**
 * Within this distance of the target height the pilot eases the throttle stick back towards
 * `APPROACH_THROTTLE`, as a pilot would, so the climb is slow when the stick is centred.
 * Centring the stick at full climb rate makes the firmware's jerk-limited stop overshoot
 * (ArduPlane SITL: 0.8 m above the target from 1.15 m/s).
 */
const EASE_M = 1.5;
/** The least climb stick while easing in: still clearly outside the throttle dead zone. */
const APPROACH_THROTTLE = 0.6;
/** Spool-up time after arming, and the wait on the ground before disarming, s. */
const SETTLE_S = 2;

/**
 * Arm, climb to a height, hover, optionally check the sticks, land, disarm, with the throttle
 * stick in an altitude-holding flight mode (mid stick = hold the height, above = climb, below =
 * descend). Outside the stick checks, roll, pitch and yaw stay centred; the mode switch stays in
 * its first position throughout.
 */
export class HoverScript implements PilotSource {
  phase: HoverPhase = "wait";
  /** Simulation time each phase began, s. */
  readonly phaseStartS: Partial<Record<HoverPhase, number>> = {};
  /** During `checks`: which check (index into `checks`) and which part of it. */
  check: { index: number; part: CheckPart } | undefined;
  private readonly target: number;
  private readonly hoverS: number;
  private readonly climb: number;
  private readonly descent: number;
  private readonly checks: readonly StickCheck[];
  private downSinceS: number | undefined;
  private retryArmAtS: number | undefined;
  /** Arm attempts the firmware refused (the propellers did not spin). */
  armAttempts = 0;

  constructor(private readonly o: HoverScriptOptions) {
    this.target = o.targetHeightM ?? 3;
    this.hoverS = o.hoverS ?? 10;
    this.climb = o.climbThrottle ?? 0.75;
    this.descent = o.descentThrottle ?? 0.35;
    this.checks = o.checks ?? [];
    this.phaseStartS.wait = 0;
  }

  /** True once the script has disarmed after landing. */
  get done(): boolean {
    return this.phase === "disarmed";
  }

  latest(t: number): PilotInput {
    const h = this.o.heightM();
    const since = t - (this.phaseStartS[this.phase] ?? 0);
    switch (this.phase) {
      case "wait":
        if (t >= (this.retryArmAtS ?? this.o.armAtS)) this.enter("arm", t);
        break;
      case "arm":
        if (since < SETTLE_S) break;
        if (this.o.propsSpinning === undefined || this.o.propsSpinning()) {
          this.enter("climb", t);
        } else {
          this.armAttempts++;
          this.retryArmAtS = t + SETTLE_S;
          this.enter("wait", t);
        }
        break;
      case "climb":
        if (h >= this.target) this.enter("hover", t);
        break;
      case "hover":
        if (since >= this.hoverS) this.enter(this.checks.length > 0 ? "checks" : "descend", t);
        break;
      case "checks":
        this.check = this.checkAt(since);
        if (this.check === undefined) this.enter("descend", t);
        break;
      case "descend":
        if (h > ON_GROUND_M) this.downSinceS = undefined;
        else if (this.downSinceS === undefined) this.downSinceS = t;
        else if (t - this.downSinceS >= 1) this.enter("landed", t);
        break;
      case "landed":
        if (since >= SETTLE_S) this.enter("disarmed", t);
        break;
      case "disarmed":
        break;
    }
    return this.input(h);
  }

  private enter(phase: HoverPhase, t: number): void {
    this.phase = phase;
    this.phaseStartS[phase] = t;
    if (phase === "checks") this.check = this.checkAt(0);
  }

  /** The check running `s` seconds into the checks phase, or undefined once all are done. */
  private checkAt(s: number): { index: number; part: CheckPart } | undefined {
    let start = 0;
    for (const [index, c] of this.checks.entries()) {
      const r = s - start;
      if (r < c.holdS) return { index, part: "out" };
      if (r < 2 * c.holdS) return { index, part: "back" };
      if (r < 2 * c.holdS + c.settleS) return { index, part: "settle" };
      start += 2 * c.holdS + c.settleS;
    }
    return undefined;
  }

  /** Climb stick: full `climbThrottle` until `EASE_M` below the target, then linearly less. */
  private climbStick(h: number): number {
    const eased = 0.5 + ((this.climb - 0.5) * (this.target - h)) / EASE_M;
    return Math.min(this.climb, Math.max(Math.min(APPROACH_THROTTLE, this.climb), eased));
  }

  private input(h: number): PilotInput {
    const armed = this.phase !== "wait" && this.phase !== "disarmed";
    const throttle =
      this.phase === "climb"
        ? this.climbStick(h)
        : this.phase === "hover" || this.phase === "checks"
          ? 0.5
          : this.phase === "descend"
            ? this.descent
            : 0;
    const p: PilotInput = { ...NEUTRAL_PILOT, throttle, buttons: { arm: armed, mode: 0 } };
    const c = this.phase === "checks" ? this.check : undefined;
    const check = c === undefined ? undefined : this.checks[c.index];
    if (c === undefined || check === undefined || c.part === "settle") return p;
    return { ...p, [check.axis]: c.part === "out" ? check.stick : -check.stick };
  }
}

export type TransitionPhase =
  | "wait"
  | "arm"
  | "climb"
  | "hover"
  | "forward"
  | "cruise"
  | "level"
  | "back"
  | "rehover"
  | "land"
  | "landed"
  | "disarmed";

/** Mode switch positions (`PilotInput.buttons.mode`) the transition script flies with. */
export interface TransitionModes {
  /** An altitude-holding VTOL mode: take off, hover, and where the transition back ends. */
  hover: number;
  /** A fixed-wing mode that holds altitude and heading with centred sticks. */
  plane: number;
  /** The VTOL landing mode: descends, lands and disarms by itself. */
  land: number;
}

export interface TransitionScriptOptions {
  /** What the pilot sees: height above where the aircraft stood before take-off, m. */
  heightM: () => number;
  /**
   * What the pilot sees: how far the nose is from straight up, degrees (0 standing on its tail in
   * hover, 90 flying level as a plane).
   */
  tiltDeg: () => number;
  /** When to flip the arm switch first, s of simulation time. */
  armAtS: number;
  /** As `HoverScriptOptions.propsSpinning`. */
  propsSpinning?: () => boolean;
  modes: TransitionModes;
  /** Climb to this height in hover before the transition, m. */
  targetHeightM: number;
  /** Hover this long before the transition and again after the transition back, s. */
  hoverS: number;
  /**
   * Once the transition to forward flight is done (the nose `PLANE_TILT_DEG` or more from
   * straight up), let the plane settle at its cruise airspeed this long (phase `cruise`), s.
   */
  cruiseS: number;
  /** Then fly straight and level with centred sticks this long (phase `level`), s. */
  levelS: number;
  /** Give up the transition to forward flight after this long, s: then the script goes back. */
  forwardTimeoutS?: number;
}

/** The nose this far from straight up (degrees) or more: the aircraft flies as a plane. */
export const PLANE_TILT_DEG = 60;
/** The nose this close to straight up (degrees) or closer: back in hover. */
export const HOVER_TILT_DEG = 20;
/** Climb stick of the transition script: a quick climb to a height with room for the transitions. */
const CLIMB_THROTTLE = 0.9;

/**
 * Arm, climb to a height in the hover mode, hover, switch to the plane mode and wait until the
 * aircraft has tipped over into level flight, fly straight and level with centred sticks, switch
 * back to the hover mode and wait until it stands upright again, hover, then switch to the landing
 * mode, which lands; disarm on the ground. Sticks stay centred throughout except the throttle in
 * the climb, so the firmware alone flies the transitions.
 */
export class TransitionScript implements PilotSource {
  phase: TransitionPhase = "wait";
  readonly phaseStartS: Partial<Record<TransitionPhase, number>> = { wait: 0 };
  private downSinceS: number | undefined;
  private retryArmAtS: number | undefined;
  armAttempts = 0;
  /** True when the transition to forward flight did not complete within `forwardTimeoutS`. */
  forwardTimedOut = false;

  constructor(private readonly o: TransitionScriptOptions) {}

  get done(): boolean {
    return this.phase === "disarmed";
  }

  latest(t: number): PilotInput {
    const h = this.o.heightM();
    const tilt = this.o.tiltDeg();
    const since = t - (this.phaseStartS[this.phase] ?? 0);
    switch (this.phase) {
      case "wait":
        if (t >= (this.retryArmAtS ?? this.o.armAtS)) this.enter("arm", t);
        break;
      case "arm":
        if (since < SETTLE_S) break;
        if (this.o.propsSpinning === undefined || this.o.propsSpinning()) {
          this.enter("climb", t);
        } else {
          this.armAttempts++;
          this.retryArmAtS = t + SETTLE_S;
          this.enter("wait", t);
        }
        break;
      case "climb":
        if (h >= this.o.targetHeightM) this.enter("hover", t);
        break;
      case "hover":
        if (since >= this.o.hoverS) this.enter("forward", t);
        break;
      case "forward":
        if (tilt >= PLANE_TILT_DEG) this.enter("cruise", t);
        else if (since >= (this.o.forwardTimeoutS ?? 20)) {
          this.forwardTimedOut = true;
          this.enter("back", t);
        }
        break;
      case "cruise":
        if (since >= this.o.cruiseS) this.enter("level", t);
        break;
      case "level":
        if (since >= this.o.levelS) this.enter("back", t);
        break;
      case "back":
        if (tilt <= HOVER_TILT_DEG) this.enter("rehover", t);
        break;
      case "rehover":
        if (since >= this.o.hoverS) this.enter("land", t);
        break;
      case "land":
        if (h > ON_GROUND_M) this.downSinceS = undefined;
        else if (this.downSinceS === undefined) this.downSinceS = t;
        else if (t - this.downSinceS >= 1) this.enter("landed", t);
        break;
      case "landed":
        if (since >= SETTLE_S) this.enter("disarmed", t);
        break;
      case "disarmed":
        break;
    }
    return this.input(h);
  }

  private enter(phase: TransitionPhase, t: number): void {
    this.phase = phase;
    this.phaseStartS[phase] = t;
  }

  private input(h: number): PilotInput {
    const p = this.phase;
    const armed = p !== "wait" && p !== "disarmed";
    const { modes } = this.o;
    const mode =
      p === "forward" || p === "cruise" || p === "level"
        ? modes.plane
        : p === "land" || p === "landed" || p === "disarmed"
          ? modes.land
          : modes.hover;
    // The climb stick eases towards mid stick (hold the height) near the target, as in the hover.
    const eased = 0.5 + ((CLIMB_THROTTLE - 0.5) * (this.o.targetHeightM - h)) / EASE_M;
    const climb = Math.min(CLIMB_THROTTLE, Math.max(APPROACH_THROTTLE, eased));
    // Throttle down to arm (the firmware refuses otherwise) and on the ground. Mid stick in the
    // air: hold the height in the VTOL modes, the cruise airspeed in the plane mode (no throttle
    // nudge). The landing mode ignores it.
    const inAir = p !== "wait" && p !== "arm" && p !== "landed" && p !== "disarmed";
    const throttle = p === "climb" ? climb : inAir ? 0.5 : 0;
    return { ...NEUTRAL_PILOT, throttle, buttons: { arm: armed, mode } };
  }
}
