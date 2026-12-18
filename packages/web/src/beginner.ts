// Beginner mode (#32): one button takes off, one lands. A small pure state machine (idle,
// starting, climbing, hovering, landing) fed by what the state and session messages report; it
// says what the pilot's switches should do and what to tell the pilot. No DOM, no I/O: `main.ts`
// feeds it every pilot tick and applies what it returns.
//
// Nothing here is a force of the simulation. The numbers below are the *controls* the page sends
// to the flight controller (stick positions, a target height); each is a named choice, not a
// physical law, and is documented as such.

/**
 * Flight mode switch positions of the profile's `MODE_SWITCH` (pilot-input.ts: 1 QHOVER, 2 QLOITER,
 * 3 QLAND; `plane` is the fourth entry, CRUISE on FLTMODE2, #36).
 */
export const MODE_SWITCH = { hover: 0, loiter: 1, land: 2, plane: 3 } as const;
/**
 * The mode a take-off selects, by switch position and the name the firmware reports. QLOITER: it
 * holds height *and* position, so an aircraft whose arrow key is released stands still instead of
 * drifting, which is what a first-time pilot expects of "hovering".
 */
export const HOVER_MODE_SWITCH = MODE_SWITCH.loiter;
export const HOVER_MODE_NAME = "QLOITER";

/** The name the firmware reports for plane flight. */
export const PLANE_MODE_NAME = "CRUISE";
/**
 * Height the aircraft climbs to before it tips over, m. Named choice: the height of the flown
 * transition test of #36 (40 m), where the tip-over sinks about 2 m and the tip back up climbs
 * about 24 m (docs/08-aerodynamics-and-mass.md); a tip-over at the 3 m of the take-off hits the ground.
 */
export const PLANE_HEIGHT_M = 40;
/** The climb to `PLANE_HEIGHT_M` is done this close to it, m. */
export const PLANE_HEIGHT_MARGIN_M = 1;
/** The nose this far from straight up (degrees) or more: the aircraft flies as a plane (as in the host's transition test). */
export const PLANE_TILT_DEG = 60;
/** The nose this close to straight up (degrees) or closer: back in hover. */
export const HOVER_TILT_DEG = 20;
/** The tip-over is given up (back to hover) after this long, s (named choice; the flown one takes about 2 s). */
export const TIP_TIMEOUT_S = 20;
/** The tip back up is given up (the landing goes on regardless) after this long, s (named choice). */
export const RETURN_TIMEOUT_S = 30;
/**
 * W / S in plane flight: throttle above and below the mid stick, which holds the cruise airspeed
 * (profile: ArduPlane CRUISE, docs/08 "Fixed-wing parameters"). Named choice: a fifth of the stick
 * either way, a clear change of speed that stays far from the stall (the firmware keeps
 * AIRSPEED_MIN).
 */
export const PLANE_SPEED_THROTTLE = 0.2;

/** Stick centre of the throttle: in QHOVER and QLOITER the firmware holds height there (ArduPlane Q modes). */
export const THROTTLE_HOLD = 0.5;
/** Throttle while the motors start: the stick down, which the firmware's arming check accepts. */
export const ARM_THROTTLE = 0;
/** Take-off target, m above the ground (the issue: "about 3 m"). */
export const TAKEOFF_HEIGHT_M = 3;
/** The take-off is done this close to the target height, m (the climb has slowed to a crawl by then). */
export const TAKEOFF_DONE_MARGIN_M = 0.15;
/** Throttle added to the hold position for the automatic climb, at full climb rate (named choice: a gentle climb). */
export const CLIMB_THROTTLE = 0.25;
/** The automatic climb eases off over this last stretch, m, so the aircraft does not overshoot the target. */
export const CLIMB_EASE_M = 1.5;
/** W or the left stick up/down: throttle above the hold position while climbing manually (named choice). */
export const MANUAL_UP_THROTTLE = 0.25;
/**
 * ... and below it while descending. Smaller than the way up: full down descends at about 2 m/s,
 * which is a crash on landing (the flown test of #22 found 0.35 gentle).
 */
export const MANUAL_DOWN_THROTTLE = 0.15;
/** Seconds the aircraft may take from "arm" to armed before the take-off is given up (named choice). */
export const START_TIMEOUT_S = 15;
/**
 * Seconds before the arm switch is pulsed again when the firmware has not armed (named choice;
 * well above the 1 s the firmware takes from the switch edge to "armed", measured on SITL).
 */
export const ARM_RETRY_S = 4;
/** Below this height, m, the aircraft counts as on the ground. */
export const GROUND_HEIGHT_M = 0.15;
/** Landing: seconds on the ground before the motors are switched off if the firmware has not (named choice). */
export const LANDED_DISARM_AFTER_S = 3;

export type AssistPhase =
  | "idle"
  | "starting"
  | "climbing"
  | "hovering"
  /** Climbing to `PLANE_HEIGHT_M` before the tip-over. */
  | "ascending"
  /** Plane mode selected, the nose going down. */
  | "tipping"
  /** Flying as a plane. */
  | "plane"
  /** Hover mode selected, the nose coming up. */
  | "returning"
  | "landing";

/** Phases in which the aircraft is flying as a plane or on its way to or from it. */
export function isPlanePhase(phase: AssistPhase): boolean {
  return phase === "ascending" || phase === "tipping" || phase === "plane" || phase === "returning";
}

/** What the flight reports, as far as the assist needs it. */
export interface AssistObservation {
  /** The session is flying (not crashed, failed or starting its firmware). */
  flying: boolean;
  /** The firmware passed its pre-arm checks. */
  readyToArm: boolean;
  /** The firmware's armed state, null while unknown. */
  armed: boolean | null;
  /** The firmware's flight mode name, null while unknown. */
  mode: string | null;
  /** Height of the aircraft's lowest point above the ground, m. */
  heightM: number | undefined;
  /** How far the nose is from straight up, degrees: 0 in hover, 90 in level flight. Undefined while unknown. */
  tiltDeg?: number | undefined;
  /** Up (+1) or down (-1) from W/S or the left stick, 0 when released. */
  manualClimb: number;
}

/** What the page does with the pilot's switches this tick. */
export interface AssistActions {
  /** Arm switch: true up, false down; undefined leaves it. */
  arm?: boolean;
  /** Mode switch position; undefined leaves it. */
  modeSwitch?: number;
}

/** Throttle for `manualClimb` (-1..1): the hold position, moved up or down. */
export function manualThrottle(climb: number): number {
  if (climb > 0) return THROTTLE_HOLD + MANUAL_UP_THROTTLE * Math.min(1, climb);
  if (climb < 0) return THROTTLE_HOLD + MANUAL_DOWN_THROTTLE * Math.max(-1, climb);
  return THROTTLE_HOLD;
}

/** Throttle for `manualClimb` (-1..1) in plane flight: W/S speed up and slow down around the cruise throttle. */
export function speedThrottle(climb: number): number {
  return THROTTLE_HOLD + PLANE_SPEED_THROTTLE * Math.min(1, Math.max(-1, climb));
}

/** Throttle of the automatic climb at `heightM`: full climb far below the target, hold at it. */
export function climbThrottle(heightM: number, targetM = TAKEOFF_HEIGHT_M): number {
  const left = targetM - heightM;
  const fraction = Math.min(1, Math.max(0, left / CLIMB_EASE_M));
  return THROTTLE_HOLD + CLIMB_THROTTLE * fraction;
}

/** What the pilot sees in plane flight: what the keys do now. */
export const PLANE_TEXT = "Flying like a plane. Arrows steer, W/S speed up and slow down";

export class FlightAssist {
  phase: AssistPhase = "idle";
  /** Seconds in the current phase (starting: since the aircraft was ready). */
  private inPhaseS = 0;
  /** `inPhaseS` when the arm switch was last asked up while starting. */
  private armAskedS: number | undefined;
  private landedS = 0;
  private failure: string | undefined;
  private landedMessage = false;
  /** Landing from plane flight: the hover comes first, the landing mode once the nose is up. */
  private levelFirst = false;

  /** The Take off button / T. Ignored unless the aircraft is on the ground and idle. */
  takeOff(): void {
    if (this.phase !== "idle") return;
    this.enter("starting");
    this.levelFirst = false;
    this.failure = undefined;
    this.landedMessage = false;
  }

  /** The Land button / L. Ignored while idle or already landing. From plane flight it returns to hover first. */
  land(): void {
    if (this.phase === "idle" || this.phase === "landing") return;
    this.levelFirst = isPlanePhase(this.phase);
    this.enter("landing");
  }

  /** The Fly like a plane button / F. Ignored unless hovering. */
  flyLikeAPlane(): void {
    if (this.phase === "hovering") this.enter("ascending");
  }

  /** The Hover button / H. Ignored unless in plane flight or on the way to it. */
  hover(): void {
    if (isPlanePhase(this.phase) && this.phase !== "returning") {
      this.enter(this.phase === "ascending" ? "hovering" : "returning");
    }
  }

  /** Back to idle, e.g. after a reset to the pad. */
  reset(): void {
    this.levelFirst = false;
    this.enter("idle");
    this.failure = undefined;
    this.landedMessage = false;
  }

  private enter(phase: AssistPhase): void {
    this.phase = phase;
    this.inPhaseS = 0;
    this.armAskedS = undefined;
    this.landedS = 0;
  }

  /**
   * One tick (`dtS` seconds since the last): moves the phase on from what the flight reports and
   * returns what the switches should do. The same observation twice gives the same actions.
   */
  update(o: AssistObservation, dtS: number): AssistActions {
    const dt = Math.max(0, dtS);
    const height = o.heightM ?? 0;
    this.inPhaseS += dt;
    if (!o.flying && this.phase !== "idle") {
      // Crashed or restarted: nothing to assist.
      this.enter("idle");
      return {};
    }
    switch (this.phase) {
      case "idle":
        // Joined a flight that is already in the air (the pilot came back from advanced controls).
        if (o.armed === true && height > GROUND_HEIGHT_M) this.enter("hovering");
        return {};
      case "starting": {
        if (o.armed === true && o.mode === HOVER_MODE_NAME) {
          this.enter("climbing");
          return { modeSwitch: HOVER_MODE_SWITCH };
        }
        if (!o.readyToArm) {
          this.inPhaseS = 0;
          this.armAskedS = undefined;
          return { modeSwitch: HOVER_MODE_SWITCH };
        }
        if (this.inPhaseS > START_TIMEOUT_S) {
          this.failure = "The motors would not start. Press T to try again.";
          this.enter("idle");
          return { arm: false };
        }
        // Mode first, arm with it. Ask once; ask again (the controller then pulses the arm switch,
        // a rising edge is what arms) only after ARM_RETRY_S: the firmware takes about 1 s from the
        // edge to "armed", and a pulse in that window drops the switch just after it armed, which
        // disarms it (flown on SITL: "Arm: Throttle (RC3) is not neutral" with the throttle up).
        const ask = this.armAskedS === undefined || this.inPhaseS - this.armAskedS >= ARM_RETRY_S;
        if (ask) this.armAskedS = this.inPhaseS;
        return ask
          ? { modeSwitch: HOVER_MODE_SWITCH, arm: true }
          : { modeSwitch: HOVER_MODE_SWITCH };
      }
      case "climbing":
        if (o.armed === false) return this.stopped();
        if (o.manualClimb !== 0 || height >= TAKEOFF_HEIGHT_M - TAKEOFF_DONE_MARGIN_M) {
          this.enter("hovering");
        }
        return {};
      case "hovering":
        if (o.armed === false) return this.stopped();
        return {};
      case "ascending":
        if (o.armed === false) return this.stopped();
        // Hover mode and the automatic climb (`throttle`) until the height for the tip-over.
        if (height >= PLANE_HEIGHT_M - PLANE_HEIGHT_MARGIN_M) {
          this.enter("tipping");
          return { modeSwitch: MODE_SWITCH.plane };
        }
        return {};
      case "tipping":
        if (o.armed === false) return this.stopped();
        if (o.tiltDeg !== undefined && o.tiltDeg >= PLANE_TILT_DEG) {
          this.enter("plane");
          return { modeSwitch: MODE_SWITCH.plane };
        }
        if (this.inPhaseS > TIP_TIMEOUT_S) {
          this.enter("returning");
          return { modeSwitch: HOVER_MODE_SWITCH };
        }
        return { modeSwitch: MODE_SWITCH.plane };
      case "plane":
        if (o.armed === false) return this.stopped();
        return { modeSwitch: MODE_SWITCH.plane };
      case "returning":
        if (o.armed === false) return this.stopped();
        if (
          (o.tiltDeg !== undefined && o.tiltDeg <= HOVER_TILT_DEG) ||
          this.inPhaseS > RETURN_TIMEOUT_S
        ) {
          this.enter("hovering");
        }
        return { modeSwitch: HOVER_MODE_SWITCH };
      case "landing": {
        if (o.armed === false) return this.stopped(true);
        // From plane flight the nose comes up first: the landing mode would not.
        if (this.levelFirst) {
          if (
            (o.tiltDeg !== undefined && o.tiltDeg <= HOVER_TILT_DEG) ||
            this.inPhaseS > RETURN_TIMEOUT_S
          ) {
            this.levelFirst = false;
          } else {
            return { modeSwitch: HOVER_MODE_SWITCH };
          }
        }
        // The pilot pushing up changes their mind.
        if (o.manualClimb > 0) {
          this.enter("hovering");
          return { modeSwitch: HOVER_MODE_SWITCH };
        }
        if (height <= GROUND_HEIGHT_M) this.landedS += dt;
        else this.landedS = 0;
        // The firmware normally disarms by itself once down; this makes sure of it.
        if (this.landedS >= LANDED_DISARM_AFTER_S)
          return { arm: false, modeSwitch: MODE_SWITCH.land };
        return { modeSwitch: MODE_SWITCH.land };
      }
    }
  }

  private stopped(landed = false): AssistActions {
    this.landedMessage = landed;
    this.enter("idle");
    return { arm: false };
  }

  /**
   * The throttle the assist wants while the pilot is not pushing up or down, or undefined for
   * "no opinion" (the hold position).
   */
  throttle(heightM: number | undefined): number | undefined {
    // Arming happens with the throttle stick down, as the advanced controls do (the real firmware
    // refused at the centre: "Throttle (RC3) is not neutral", flown on SITL).
    if (this.phase === "starting") return ARM_THROTTLE;
    if (this.phase === "ascending") return climbThrottle(heightM ?? 0, PLANE_HEIGHT_M);
    return this.phase === "climbing" ? climbThrottle(heightM ?? 0) : undefined;
  }

  /** Plain words for the pilot: what is happening and what to do next. */
  text(o: Pick<AssistObservation, "flying" | "readyToArm">): string {
    switch (this.phase) {
      case "idle":
        if (this.failure !== undefined) return this.failure;
        if (!o.flying) return "Getting the simulator ready...";
        // After a landing the firmware reports "not ready" for a moment; Take off waits for it.
        if (this.landedMessage) return "Landed. Press T to take off again.";
        if (!o.readyToArm) return "Getting ready... almost there.";
        return "Ready. Press T to take off.";
      case "starting":
        return o.readyToArm ? "Starting motors..." : "Getting ready... almost there.";
      case "climbing":
        return "Climbing...";
      case "hovering":
        return "Hovering. Use the arrow keys to fly";
      case "ascending":
        return "Climbing to a safe height first...";
      case "tipping":
        return "Tipping over...";
      case "plane":
        return PLANE_TEXT;
      case "returning":
        return "Coming back to hover...";
      case "landing":
        return this.levelFirst ? "Coming back to hover, then landing..." : "Landing...";
    }
  }
}
