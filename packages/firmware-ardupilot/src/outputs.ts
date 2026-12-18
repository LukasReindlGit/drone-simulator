// Servo outputs (PWM in µs) → actuator commands. The concrete map for an aircraft comes from the
// firmware profile; this file only defines its shape and the conversion.
import type { ActuatorCommands, ActuatorId } from "@drone-sim/physics";

/**
 * One ArduPilot servo output driving one actuator. The PWM limits are the output's SERVOn_MIN,
 * SERVOn_TRIM and SERVOn_MAX parameters (ArduPilot docs, "Servo output options"; for motors the
 * output is scaled between the motor PWM limits the profile sets in the same parameters).
 */
export type OutputChannel =
  | { channel: number; actuator: ActuatorId; kind: "motor"; pwmMinUs: number; pwmMaxUs: number }
  | {
      channel: number;
      actuator: ActuatorId;
      kind: "servo";
      pwmMinUs: number;
      pwmTrimUs: number;
      pwmMaxUs: number;
    };

/** Output channel → actuator. `channel` is 1-based, as ArduPilot numbers SERVO1, SERVO2, … */
export type OutputMap = readonly OutputChannel[];

const clamp = (x: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, x));

/**
 * Maps the PWM of one servo packet to actuator commands.
 *
 * - Motor: linear between the PWM limits, command = (pwm − min) / (max − min), clamped to 0..1.
 *   ArduPilot applies its thrust linearisation before the PWM, so the physics' thrust curve maps
 *   this command to thrust.
 * - Servo: linear on each side of trim, −1 at min, 0 at trim, +1 at max, clamped to −1..1.
 * - PWM 0, or a channel the packet does not carry, means the output is not running. SITL sends
 *   0 on every channel until the firmware has initialised its outputs (seen with Plane-4.7.3).
 *   A motor then gets 0 (stopped). A servo gets 0 (trim): a necessary approximation, since a real
 *   servo without pulses holds its last position.
 */
export function pwmToActuators(pwm: readonly number[], map: OutputMap): ActuatorCommands {
  const out: Record<ActuatorId, number> = {};
  for (const ch of map) {
    const p = pwm[ch.channel - 1] ?? 0;
    if (p === 0) {
      out[ch.actuator] = 0;
    } else if (ch.kind === "motor") {
      out[ch.actuator] = clamp((p - ch.pwmMinUs) / (ch.pwmMaxUs - ch.pwmMinUs), 0, 1);
    } else if (p >= ch.pwmTrimUs) {
      out[ch.actuator] = clamp((p - ch.pwmTrimUs) / (ch.pwmMaxUs - ch.pwmTrimUs), 0, 1);
    } else {
      out[ch.actuator] = clamp((p - ch.pwmTrimUs) / (ch.pwmTrimUs - ch.pwmMinUs), -1, 0);
    }
  }
  return out;
}

/** Checks a map before use: channels in range, no channel or actuator twice, sane PWM limits. */
export function validateOutputMap(map: OutputMap, channels = 32): void {
  const seenChannels = new Set<number>();
  const seenActuators = new Set<ActuatorId>();
  for (const ch of map) {
    if (!Number.isInteger(ch.channel) || ch.channel < 1 || ch.channel > channels) {
      throw new RangeError(`output channel ${ch.channel} outside 1..${channels}`);
    }
    if (seenChannels.has(ch.channel)) throw new RangeError(`output channel ${ch.channel} twice`);
    if (seenActuators.has(ch.actuator)) throw new RangeError(`actuator ${ch.actuator} twice`);
    seenChannels.add(ch.channel);
    seenActuators.add(ch.actuator);
    const trim = ch.kind === "servo" ? ch.pwmTrimUs : ch.pwmMinUs;
    const ok =
      [ch.pwmMinUs, trim, ch.pwmMaxUs].every((x) => Number.isFinite(x) && x > 0) &&
      ch.pwmMinUs <= trim &&
      trim <= ch.pwmMaxUs &&
      ch.pwmMinUs < ch.pwmMaxUs &&
      (ch.kind === "motor" || (ch.pwmMinUs < ch.pwmTrimUs && ch.pwmTrimUs < ch.pwmMaxUs));
    if (!ok) throw new RangeError(`output channel ${ch.channel}: bad PWM limits`);
  }
}
