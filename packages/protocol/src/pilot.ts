// What the pilot commands, firmware-agnostic (docs/07-architecture.md section 4, "Gamepad path").
// A gamepad in the browser or a script on the host produces it; the firmware profile turns it into
// the firmware's RC channels. The physics never sees it.

/** Sticks and switches of the pilot, as a radio transmitter would have them. */
export interface PilotInput {
  /** Roll stick, -1 (full left) .. +1 (full right). */
  roll: number;
  /** Pitch stick, -1 (full forward, nose down) .. +1 (full back, nose up). */
  pitch: number;
  /** Yaw stick, -1 (full left) .. +1 (full right). */
  yaw: number;
  /** Throttle stick, 0 (low) .. 1 (high). */
  throttle: number;
  buttons: {
    /** Arm switch: true asks the firmware to arm, false to disarm. */
    arm: boolean;
    /**
     * Flight mode switch position, 0-based. Which flight mode each position selects is the
     * firmware profile's business.
     */
    mode: number;
  };
  /**
   * Set by the host, never sent by a browser: the pilot link is lost (no pilot message for
   * `PILOT_TIMEOUT_S`). The firmware profile then sends what a receiver in failsafe sends; the
   * other fields keep their last values (the arm switch too: a lost link must not disarm in the
   * air, ArduPilot's own failsafe decides what happens).
   */
  failsafe?: boolean;
}

/** No pilot message for this long counts as a lost pilot link, s (docs/07-architecture.md section 8). */
export const PILOT_TIMEOUT_S = 0.5;

/** Sticks centred, throttle low, disarmed, mode switch in its first position. */
export const NEUTRAL_PILOT: PilotInput = {
  roll: 0,
  pitch: 0,
  yaw: 0,
  throttle: 0,
  buttons: { arm: false, mode: 0 },
};
