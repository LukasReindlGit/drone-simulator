// Pilot input in the browser (docs/07-architecture.md section 4, "Gamepad path"): the Gamepad API
// ("standard" mapping) or the keyboard become a firmware-agnostic `PilotInput`. Pure and free of
// the DOM, so tests can drive it with mocked gamepads; `main.ts` polls the real ones.
import {
  encodeMessage,
  NEUTRAL_PILOT,
  type PilotInput,
  PROTOCOL_VERSION,
} from "@drone-sim/protocol";
import {
  THROTTLE_HOLD as BEGINNER_THROTTLE_HOLD,
  manualThrottle,
  speedThrottle,
} from "./beginner.js";

/** The part of the Gamepad API this module reads. A real `Gamepad` fits. */
export interface GamepadLike {
  /** "standard" when the browser recognises the layout; anything else is not mapped. */
  mapping: string;
  connected: boolean;
  axes: readonly number[];
  buttons: readonly { pressed: boolean }[];
}

/**
 * Standard gamepad layout (W3C Gamepad spec, section "Standard Gamepad layout"): axes 0/1 are the
 * left stick (x right, y down), axes 2/3 the right stick.
 */
export const AXIS = { leftX: 0, leftY: 1, rightX: 2, rightY: 3 } as const;
/** Standard layout button indices: bottom face (A), right face (B), left face (X), top face (Y), Back, Start. */
export const BUTTON = { a: 0, b: 1, x: 2, y: 3, back: 8, start: 9 } as const;

/** Stick travel below this (of the full -1..1) counts as centred. A common value for pad drift. */
export const DEADZONE = 0.1;
/** Keyboard "stick" deflection for roll, pitch and yaw; they spring back to centre on release. */
export const KEY_STICK = 0.5;
/**
 * How fast W and S move the keyboard throttle, per second of holding the key: the whole range in
 * 2 s. The throttle stays where it was left, like a radio's throttle stick (#22).
 */
export const KEY_THROTTLE_RATE = 0.5;
/** Space puts the keyboard throttle here: centre, "hold height" in QHOVER and QLOITER. */
export const THROTTLE_HOLD = BEGINNER_THROTTLE_HOLD;
/**
 * ArduPilot arms on the switch's rising edge only (RC6_OPTION 153), and takes a new switch position
 * once it has held for 200 ms (`SWITCH_DEBOUNCE_TIME_MS` in RC_Channel.cpp). Arming while the switch
 * is already up therefore drops it this long first, so the firmware sees a fresh edge.
 */
export const ARM_PULSE_LOW_S = 0.3;
/**
 * A second arm press only pulses once the switch has been up this long without the firmware
 * reporting armed: sooner, the first edge may still be on its way (debounce, state latency).
 */
export const ARM_RETRY_AFTER_S = 1;

/** One row of the mapping the UI shows. */
export interface MappingRow {
  control: string;
  gamepad: string;
  keyboard: string;
}

/**
 * What each control does, the same data the code below implements, shown in the UI. Mode 2 layout
 * of a radio transmitter: left stick throttle and yaw, right stick pitch and roll. The throttle
 * stick of a gamepad springs back to the centre, which is "hold height" in QHOVER and QLOITER.
 */
export const MAPPING: readonly MappingRow[] = [
  { control: "Arm", gamepad: "Start", keyboard: "Enter" },
  { control: "Disarm", gamepad: "Back", keyboard: "Backspace" },
  { control: "Throttle up / down (stays put)", gamepad: "Left stick up/down", keyboard: "W / S" },
  { control: "Hold height (throttle centre)", gamepad: "Centre left stick", keyboard: "Space" },
  { control: "Yaw", gamepad: "Left stick left/right", keyboard: "A / D" },
  { control: "Pitch (up = forward)", gamepad: "Right stick up/down", keyboard: "↑ / ↓" },
  { control: "Roll", gamepad: "Right stick left/right", keyboard: "← / →" },
  { control: "QHOVER", gamepad: "X", keyboard: "1" },
  { control: "QLOITER", gamepad: "Y", keyboard: "2" },
  { control: "QLAND", gamepad: "B", keyboard: "3" },
  { control: "Camera view", gamepad: "–", keyboard: "C" },
  { control: "Reset to the pad", gamepad: "–", keyboard: "R" },
];

/** The beginner screen's key list (#32): everyday words, the keyboard only. */
export const BEGINNER_MAPPING: readonly MappingRow[] = [
  { control: "Take off", gamepad: "–", keyboard: "T" },
  { control: "Land", gamepad: "–", keyboard: "L" },
  { control: "Fly like a plane", gamepad: "–", keyboard: "F" },
  { control: "Back to hover", gamepad: "–", keyboard: "H" },
  { control: "Up / down", gamepad: "–", keyboard: "W / S" },
  { control: "Turn left / right", gamepad: "–", keyboard: "A / D" },
  { control: "Move forward / back", gamepad: "–", keyboard: "↑ / ↓" },
  { control: "Move left / right", gamepad: "–", keyboard: "← / →" },
  { control: "Change the view", gamepad: "–", keyboard: "C" },
  { control: "Start over on the pad", gamepad: "–", keyboard: "R" },
];

/**
 * The beginner screen's keys while the aircraft flies as a plane (#37): the same keys, other
 * meanings. The arrows are the stick: left/right bank and turn, up pushes the nose down (dive),
 * down pulls it up (climb); W/S are the throttle (speed).
 */
export const PLANE_MAPPING: readonly MappingRow[] = [
  { control: "Back to hover", gamepad: "–", keyboard: "H" },
  { control: "Land (hover first)", gamepad: "–", keyboard: "L" },
  { control: "Steer left / right", gamepad: "–", keyboard: "← / →" },
  { control: "Dive / climb", gamepad: "–", keyboard: "↑ / ↓" },
  { control: "Speed up / slow down", gamepad: "–", keyboard: "W / S" },
  { control: "Change the view", gamepad: "–", keyboard: "C" },
];

/** Mode switch position of each mode button (`PilotInput.buttons.mode`; the profile's `MODE_SWITCH`). */
const GAMEPAD_MODE: readonly (readonly [number, number])[] = [
  [BUTTON.x, 0],
  [BUTTON.y, 1],
  [BUTTON.b, 2],
];
const KEY_MODE: Readonly<Record<string, number>> = { Digit1: 0, Digit2: 1, Digit3: 2 };

/** Dead zone, rescaled so the output still reaches ±1 at full travel. */
export function deadzone(x: number, zone = DEADZONE): number {
  const a = Math.abs(x);
  if (!Number.isFinite(a) || a <= zone) return 0;
  return Math.sign(x) * Math.min(1, (a - zone) / (1 - zone));
}

/** Sticks of one source, before the arm and mode switches are added. */
interface Sticks {
  roll: number;
  pitch: number;
  yaw: number;
  throttle: number;
}

/** `PilotInput` sticks of a standard-mapping gamepad. */
export function gamepadSticks(pad: GamepadLike): Sticks {
  const axis = (i: number) => deadzone(pad.axes[i] ?? 0);
  return {
    roll: axis(AXIS.rightX),
    // Stick up reads -1; pitch -1 is "forward, nose down" in `PilotInput`: the same sign.
    pitch: axis(AXIS.rightY),
    yaw: axis(AXIS.leftX),
    // Stick up (-1) is full throttle (1); centre 0.5.
    throttle: (1 - axis(AXIS.leftY)) / 2,
  };
}

/** +1, −1 or 0: which of two opposite keys is held. */
function keyDirection(down: ReadonlySet<string>, plus: string, minus: string): number {
  return (down.has(plus) ? 1 : 0) - (down.has(minus) ? 1 : 0);
}

/**
 * `PilotInput` sticks of the keys held (`KeyboardEvent.code` values) and the keyboard throttle,
 * which is not a stick that springs back but a value the keys move (`keyboardThrottle`).
 */
export function keyboardSticks(down: ReadonlySet<string>, throttle: number): Sticks {
  return {
    roll: KEY_STICK * keyDirection(down, "ArrowRight", "ArrowLeft"),
    // Arrow up is forward = pitch -1.
    pitch: KEY_STICK * keyDirection(down, "ArrowDown", "ArrowUp"),
    yaw: KEY_STICK * keyDirection(down, "KeyD", "KeyA"),
    throttle,
  };
}

/** The keyboard throttle after `dtS` seconds of W or S held: moved at `KEY_THROTTLE_RATE`, 0..1. */
export function keyboardThrottle(throttle: number, down: ReadonlySet<string>, dtS: number): number {
  const moved =
    throttle + KEY_THROTTLE_RATE * keyDirection(down, "KeyW", "KeyS") * Math.max(0, dtS);
  return Math.min(1, Math.max(0, moved));
}

/** Which input is flying the aircraft right now. */
export type PilotSourceName = "gamepad" | "keyboard" | "touch";

/** The on-screen sticks (touch-sticks.ts) as `read` takes them: the sticks, and whether a finger is on one. */
export interface TouchState extends Sticks {
  active: boolean;
  /** The left stick's vertical deflection, up positive, -1..1 (beginner mode: climb and descend). */
  lift?: number;
}

/**
 * Turns gamepads and keys into `PilotInput`, keeping what a radio's switches keep: arm and the mode
 * position stay where the last press put them. The first standard-mapping gamepad that is connected
 * flies; without one the keyboard does. Buttons act on the press, not while held.
 *
 * A gamepad that was flying and disappears is a lost transmitter, not a pilot who let go of the
 * sticks: `read` returns undefined (nothing is sent, the host's 0.5 s timeout starts the failsafe)
 * until the gamepad is back or the pilot presses a key on purpose.
 */
export class PilotController {
  private armed = false;
  private mode = 0;
  private readonly held = new Set<string>();
  private pressedLast = new Set<number>();
  private padLost = false;
  /** The keyboard throttle: starts low, moved by W and S, stays where it is left. */
  private throttle = 0;
  /** Seconds the arm switch still reads low before it goes up again (see `ARM_PULSE_LOW_S`). */
  private armLowS = 0;
  /** Seconds the arm switch has been up (pulse included). */
  private armUpS = 0;
  /** Whether the firmware reported armed last (`setFirmwareArmed`). */
  private fwArmed = false;
  /** The source of the last `read`. */
  source: PilotSourceName = "keyboard";
  /**
   * Beginner mode (#32): the keyboard and the touch sticks have no throttle level to manage. W/S
   * (or the left stick up/down) climb and descend and the throttle springs back to the hold
   * position; `assistThrottle` (the automatic take-off climb) fills in while nobody pushes. The
   * arm and mode keys do nothing: the Take off and Land buttons own the switches.
   */
  beginner = false;
  /**
   * Plane flight (#37, beginner mode): W/S and the left stick up/down are the speed (the throttle
   * around the cruise throttle) instead of the climb rate.
   */
  planeFlight = false;
  /** The throttle the take-off assist wants while the pilot is not pushing up or down. */
  assistThrottle: number | undefined;
  /** Up (+1), down (-1) or 0: what the pilot's keys or left stick ask of the height, as of the last `read`. */
  manualClimb = 0;

  /** `KeyboardEvent.code` of a key that went down; returns true if the page should not act on it too. */
  keyDown(code: string): boolean {
    this.held.add(code);
    this.padLost = false;
    if (this.beginner && BEGINNER_IGNORED_KEYS.has(code)) return code in OWNED_KEYS;
    if (code === "Enter") this.setArmed(true);
    else if (code === "Backspace") this.setArmed(false);
    else if (code === "Space") this.throttle = THROTTLE_HOLD;
    else if (code in KEY_MODE) this.mode = KEY_MODE[code] as number;
    return code in OWNED_KEYS;
  }

  /** The keyboard throttle goes to the hold position (leaving beginner mode in the air must not drop it). */
  holdThrottle(): void {
    this.throttle = THROTTLE_HOLD;
  }

  /** The aircraft is back on its pad with a fresh firmware: switches off, throttle low. */
  resetSwitches(): void {
    this.setArmed(false);
    this.mode = 0;
    this.throttle = 0;
  }

  keyUp(code: string): void {
    this.held.delete(code);
  }

  /** Window lost focus: no key is down any more, as far as the page can know. */
  releaseKeys(): void {
    this.held.clear();
  }

  /**
   * Flips the arm switch (keys, buttons). Arming with the switch already up while the firmware is
   * still disarmed (it refused the first try, e.g. before its pre-arm checks passed) drops the switch
   * for `ARM_PULSE_LOW_S` first: ArduPilot only arms on a rising edge.
   */
  setArmed(armed: boolean): void {
    // Never while the firmware is armed: the switch going low disarms it (ARMDISARM).
    const retry = armed && this.armed && !this.fwArmed && this.armUpS >= ARM_RETRY_AFTER_S;
    this.armLowS = retry ? ARM_PULSE_LOW_S : armed ? this.armLowS : 0;
    if (retry || armed !== this.armed) this.armUpS = 0;
    this.armed = armed;
  }

  /**
   * What the firmware reports (session `armed`). When it disarms by itself (landed, timeout) the
   * switch follows it down, as a pilot flips a radio's switch back, so the next arm is a rising edge.
   */
  setFirmwareArmed(armed: boolean): void {
    if (this.fwArmed && !armed) this.setArmed(false);
    this.fwArmed = armed;
  }

  setMode(mode: number): void {
    this.mode = mode;
  }

  /**
   * The pilot input now, or undefined while a gamepad that was flying is gone. `pads` is what
   * `navigator.getGamepads()` returned; `dtS` the time since the last read, which the keyboard
   * throttle moves by.
   */
  read(
    pads: readonly (GamepadLike | null)[],
    dtS = 1 / PILOT_RATE_HZ,
    touch?: TouchState,
  ): PilotInput | undefined {
    const pad = pads.find((p) => p?.connected && p.mapping === "standard");
    let sticks: Sticks;
    if (pad === undefined && this.source === "gamepad") this.padLost = true;
    if (pad === undefined && touch !== undefined && (!this.padLost || touch.active)) {
      // The on-screen sticks fly when the pilot switched them on and no gamepad is connected. After
      // a lost gamepad they take over only once a finger is on a stick: a deliberate act.
      this.source = "touch";
      this.padLost = false;
      this.pressedLast = new Set();
      sticks = { roll: touch.roll, pitch: touch.pitch, yaw: touch.yaw, throttle: touch.throttle };
      if (this.beginner) {
        this.manualClimb = touch.lift ?? 0;
        sticks.throttle = this.beginnerThrottle();
      }
    } else if (pad !== undefined && pad !== null) {
      this.source = "gamepad";
      this.padLost = false;
      const pressed = new Set(pad.buttons.flatMap((b, i) => (b.pressed ? [i] : [])));
      const edge = (i: number) => pressed.has(i) && !this.pressedLast.has(i);
      if (edge(BUTTON.start)) this.setArmed(true);
      if (edge(BUTTON.back)) this.setArmed(false);
      for (const [button, mode] of GAMEPAD_MODE) if (edge(button)) this.mode = mode;
      this.pressedLast = pressed;
      sticks = gamepadSticks(pad);
    } else {
      if (this.source === "gamepad") this.padLost = true;
      this.source = "keyboard";
      if (this.padLost) return undefined;
      this.pressedLast = new Set();
      if (this.beginner) {
        this.manualClimb = keyDirection(this.held, "KeyW", "KeyS");
        sticks = keyboardSticks(this.held, this.beginnerThrottle());
      } else {
        this.throttle = keyboardThrottle(this.throttle, this.held, dtS);
        sticks = keyboardSticks(this.held, this.throttle);
      }
    }
    const arm = this.armed && this.armLowS <= 0;
    this.armLowS = Math.max(0, this.armLowS - Math.max(0, dtS));
    if (this.armed) this.armUpS += Math.max(0, dtS);
    return { ...NEUTRAL_PILOT, ...sticks, buttons: { arm, mode: this.mode } };
  }

  /** Beginner throttle: the pilot's push, else the assist's, else the hold position. */
  private beginnerThrottle(): number {
    if (this.planeFlight) return speedThrottle(this.manualClimb);
    if (this.manualClimb !== 0) return manualThrottle(this.manualClimb);
    return this.assistThrottle ?? THROTTLE_HOLD;
  }
}

/** Keys of the advanced layout that do nothing in beginner mode (the buttons do these jobs). */
const BEGINNER_IGNORED_KEYS: ReadonlySet<string> = new Set([
  "Enter",
  "Backspace",
  "Space",
  "Digit1",
  "Digit2",
  "Digit3",
]);

/** True for keys the page acts on: the browser must not scroll or navigate on them, repeats too. */
export function ownsKey(code: string): boolean {
  return code in OWNED_KEYS;
}

/** Keys the page owns: the browser must not scroll or navigate on them. */
const OWNED_KEYS: Readonly<Record<string, true>> = {
  KeyW: true,
  KeyA: true,
  KeyS: true,
  KeyD: true,
  ArrowUp: true,
  ArrowDown: true,
  ArrowLeft: true,
  ArrowRight: true,
  Enter: true,
  Backspace: true,
  Digit1: true,
  Digit2: true,
  Digit3: true,
  Space: true,
  KeyC: true,
  KeyR: true,
  KeyT: true,
  KeyL: true,
  KeyF: true,
  KeyH: true,
};

/**
 * Counts the pilot messages: `seq` goes up by one per message, which the host uses to drop old
 * ones (protocol v1).
 */
export class PilotMessageFactory {
  private seq = 0;

  next(input: PilotInput): string {
    this.seq += 1;
    return encodeMessage({
      v: PROTOCOL_VERSION,
      type: "pilot",
      seq: this.seq,
      roll: input.roll,
      pitch: input.pitch,
      yaw: input.yaw,
      throttle: input.throttle,
      buttons: input.buttons,
    });
  }
}

/** The pilot message rate, Hz (docs/07-architecture.md: about 50 Hz). */
export const PILOT_RATE_HZ = 50;
