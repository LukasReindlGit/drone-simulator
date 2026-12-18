// Pilot input in the browser (docs/07-architecture.md section 4, "Gamepad path"): the Gamepad API
// ("standard" mapping) or the keyboard become a firmware-agnostic `PilotInput`. Pure and free of
// the DOM, so tests can drive it with mocked gamepads; `main.ts` polls the real ones.
import {
  encodeMessage,
  NEUTRAL_PILOT,
  type PilotInput,
  PROTOCOL_VERSION,
} from "@drone-sim/protocol";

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
/** Keyboard "stick" deflection for roll, pitch and yaw, and the throttle offset from centre. */
export const KEY_STICK = 0.5;
export const KEY_THROTTLE = 0.25;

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
  { control: "Throttle (centre = hold height)", gamepad: "Left stick up/down", keyboard: "W / S" },
  { control: "Yaw", gamepad: "Left stick left/right", keyboard: "A / D" },
  { control: "Pitch (up = forward)", gamepad: "Right stick up/down", keyboard: "↑ / ↓" },
  { control: "Roll", gamepad: "Right stick left/right", keyboard: "← / →" },
  { control: "Arm", gamepad: "Start", keyboard: "Enter" },
  { control: "Disarm", gamepad: "Back", keyboard: "Backspace" },
  { control: "QHOVER", gamepad: "X", keyboard: "1" },
  { control: "QLOITER", gamepad: "Y", keyboard: "2" },
  { control: "QLAND", gamepad: "B", keyboard: "3" },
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

/** `PilotInput` sticks of the keys held (`KeyboardEvent.code` values). */
export function keyboardSticks(down: ReadonlySet<string>): Sticks {
  const dir = (plus: string, minus: string) => (down.has(plus) ? 1 : 0) - (down.has(minus) ? 1 : 0);
  return {
    roll: KEY_STICK * dir("ArrowRight", "ArrowLeft"),
    // Arrow up is forward = pitch -1.
    pitch: KEY_STICK * dir("ArrowDown", "ArrowUp"),
    yaw: KEY_STICK * dir("KeyD", "KeyA"),
    throttle: 0.5 + KEY_THROTTLE * dir("KeyW", "KeyS"),
  };
}

/** Which input is flying the aircraft right now. */
export type PilotSourceName = "gamepad" | "keyboard";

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
  /** The source of the last `read`. */
  source: PilotSourceName = "keyboard";

  /** `KeyboardEvent.code` of a key that went down; returns true if the page should not act on it too. */
  keyDown(code: string): boolean {
    this.held.add(code);
    this.padLost = false;
    if (code === "Enter") this.armed = true;
    else if (code === "Backspace") this.armed = false;
    else if (code in KEY_MODE) this.mode = KEY_MODE[code] as number;
    return code in OWNED_KEYS;
  }

  keyUp(code: string): void {
    this.held.delete(code);
  }

  /** Window lost focus: no key is down any more, as far as the page can know. */
  releaseKeys(): void {
    this.held.clear();
  }

  /** Flips the switches from the page's buttons. */
  setArmed(armed: boolean): void {
    this.armed = armed;
  }

  setMode(mode: number): void {
    this.mode = mode;
  }

  /**
   * The pilot input now, or undefined while a gamepad that was flying is gone. `pads` is what
   * `navigator.getGamepads()` returned.
   */
  read(pads: readonly (GamepadLike | null)[]): PilotInput | undefined {
    const pad = pads.find((p) => p?.connected && p.mapping === "standard");
    let sticks: Sticks;
    if (pad !== undefined && pad !== null) {
      this.source = "gamepad";
      this.padLost = false;
      const pressed = new Set(pad.buttons.flatMap((b, i) => (b.pressed ? [i] : [])));
      const edge = (i: number) => pressed.has(i) && !this.pressedLast.has(i);
      if (edge(BUTTON.start)) this.armed = true;
      if (edge(BUTTON.back)) this.armed = false;
      for (const [button, mode] of GAMEPAD_MODE) if (edge(button)) this.mode = mode;
      this.pressedLast = pressed;
      sticks = gamepadSticks(pad);
    } else {
      if (this.source === "gamepad") this.padLost = true;
      this.source = "keyboard";
      if (this.padLost) return undefined;
      this.pressedLast = new Set();
      sticks = keyboardSticks(this.held);
    }
    return { ...NEUTRAL_PILOT, ...sticks, buttons: { arm: this.armed, mode: this.mode } };
  }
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
