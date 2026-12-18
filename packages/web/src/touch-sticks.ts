// Two on-screen thumb sticks (#26): finger positions become roll, pitch, yaw and throttle. Pure and
// free of the DOM (positions are plain numbers in CSS pixels), so tests drive it with simulated
// touches; `touch-ui.ts` feeds it from Pointer Events.
//
// Mode 2 layout of a radio transmitter, as the gamepad (pilot-input.ts): the left stick is
// throttle (vertical) and yaw (horizontal), the right stick pitch (vertical) and roll (horizontal).
//
// Both sticks are floating: the point where a finger lands is the stick's centre, so a thumb never
// causes a jump. The left stick's throttle is not sprung: like a radio's throttle stick it stays
// where the finger left it, and a new touch moves it relative to where it is. Yaw, pitch and roll
// spring back to the centre on release.
import { deadzone } from "./pilot-input.js";

/** The two sticks. */
export type StickName = "left" | "right";

/** Finger travel, in CSS pixels, from the stick's centre to its full deflection (a 6" phone, thumb). */
export const STICK_RADIUS_PX = 70;

/** Stick sample for `PilotInput`: the part `PilotController.read` takes. */
export interface TouchSticksValue {
  roll: number;
  pitch: number;
  yaw: number;
  throttle: number;
  /** The left stick's vertical deflection with the dead zone, finger up positive (beginner mode). */
  lift: number;
}

/** Where a stick's knob sits, each -1..1 from the stick's centre; y grows downwards on screen. */
export interface Knob {
  x: number;
  y: number;
}

const clamp = (x: number, lo: number, hi: number): number => Math.min(hi, Math.max(lo, x));

/** One finger's offset from where it landed, as a fraction of the radius, clamped to -1..1. */
export function stickOffset(delta: number, radiusPx = STICK_RADIUS_PX): number {
  if (!Number.isFinite(delta)) return 0;
  return clamp(delta / radiusPx, -1, 1);
}

/**
 * The throttle after the left finger moved `dyPx` down (screen coordinates) from where it landed,
 * when it landed at `throttle0`. Moving the finger up by the full radius raises the throttle by 0.5,
 * so the whole 0..1 range is two radii of travel (the knob's -1..1).
 */
export function throttleAfterDrag(
  throttle0: number,
  dyPx: number,
  radiusPx = STICK_RADIUS_PX,
): number {
  if (!Number.isFinite(dyPx)) return throttle0;
  return clamp(throttle0 - dyPx / (2 * radiusPx), 0, 1);
}

interface Grab {
  stick: StickName;
  /** Where the finger landed. */
  x0: number;
  y0: number;
  /** Throttle at the landing (left stick only). */
  throttle0: number;
  /** Raw offsets from the landing point, -1..1. */
  ox: number;
  oy: number;
}

/**
 * The state of both sticks. A finger is identified by its pointer id; it controls the stick it
 * landed on until it lifts or is cancelled, wherever it goes on the screen (a finger sliding off a
 * stick keeps controlling it, the offset is clamped).
 */
export class TouchSticks {
  private readonly grabs = new Map<number, Grab>();
  /** The left stick's throttle: stays after release. Starts low, as the keyboard's. */
  private throttle = 0;
  /**
   * Beginner mode (#32): the left stick springs back like the others (its vertical travel is
   * `lift`, climb and descend) and its knob follows the finger instead of showing a throttle level.
   */
  sprung = false;
  constructor(private readonly radiusPx = STICK_RADIUS_PX) {}

  /** A finger landed on `stick` at (x, y). Ignored when that stick already has a finger. */
  grab(stick: StickName, id: number, x: number, y: number): boolean {
    if (this.grabs.has(id) || this.fingerOn(stick) !== undefined) return false;
    this.grabs.set(id, { stick, x0: x, y0: y, throttle0: this.throttle, ox: 0, oy: 0 });
    return true;
  }

  /** A finger moved to (x, y). Fingers that grabbed nothing are ignored. */
  move(id: number, x: number, y: number): void {
    const g = this.grabs.get(id);
    if (g === undefined) return;
    g.ox = stickOffset(x - g.x0, this.radiusPx);
    g.oy = stickOffset(y - g.y0, this.radiusPx);
    if (g.stick === "left") this.throttle = throttleAfterDrag(g.throttle0, y - g.y0, this.radiusPx);
  }

  /** A finger lifted (or was cancelled): its stick springs back, the throttle stays. */
  release(id: number): void {
    this.grabs.delete(id);
  }

  /**
   * The page lost the touches (tab hidden, rotation, `pointercancel`): every stick goes neutral,
   * i.e. roll, pitch and yaw to the centre. The throttle stays where it was, like the keyboard's
   * after a lost focus: a throttle stick of a radio does not move by itself, and raising it to
   * "hold height" on the ground would be a take-off nobody asked for.
   */
  releaseAll(): void {
    this.grabs.clear();
  }

  /** The throttle goes to the hold position (leaving beginner mode in the air must not drop it). */
  holdThrottle(): void {
    this.throttle = 0.5;
  }

  /** The throttle goes back to zero (a new flight on the pad). */
  resetThrottle(): void {
    this.throttle = 0;
  }

  /** True while at least one finger is on a stick. */
  get active(): boolean {
    return this.grabs.size > 0;
  }

  /** The pointer id on `stick`, if any. */
  fingerOn(stick: StickName): number | undefined {
    for (const [id, g] of this.grabs) if (g.stick === stick) return id;
    return undefined;
  }

  /**
   * Roll, pitch, yaw and throttle for `PilotInput`, with the same dead zone as a gamepad. Pitch up
   * (finger up) is forward = -1, as for the gamepad and the arrow keys.
   */
  value(): TouchSticksValue {
    const left = this.offsetOf("left");
    const right = this.offsetOf("right");
    return {
      roll: deadzone(right.x),
      pitch: deadzone(right.y),
      yaw: deadzone(left.x),
      throttle: this.throttle,
      // Finger up is up: beginner mode climbs with it (the sprung stick, no throttle level).
      lift: -deadzone(left.y) || 0,
    };
  }

  /** Where the knob of `stick` is, for drawing. The left knob's height is the throttle, always. */
  knob(stick: StickName): Knob {
    const o = this.offsetOf(stick);
    return stick === "left" && !this.sprung ? { x: o.x, y: 1 - 2 * this.throttle } : o;
  }

  /** Where the finger on `stick` landed, or undefined while none touches it. */
  landing(stick: StickName): { x: number; y: number } | undefined {
    for (const g of this.grabs.values()) if (g.stick === stick) return { x: g.x0, y: g.y0 };
    return undefined;
  }

  /**
   * Where to draw the base of `stick` so that its knob is under the finger: the landing point for
   * the right stick; for the left stick shifted so that the knob, which shows the throttle, sits
   * where the finger is. Undefined while no finger touches it (draw it at its resting place).
   */
  baseCentre(stick: StickName): { x: number; y: number } | undefined {
    const g = [...this.grabs.values()].find((x) => x.stick === stick);
    if (g === undefined) return undefined;
    if (stick === "right" || this.sprung) return { x: g.x0, y: g.y0 };
    const knob = this.knob("left");
    return { x: g.x0, y: g.y0 + (g.oy - knob.y) * this.radiusPx };
  }

  private offsetOf(stick: StickName): Knob {
    for (const g of this.grabs.values()) if (g.stick === stick) return { x: g.ox, y: g.oy };
    return { x: 0, y: 0 };
  }
}

/**
 * Whether the touch controls should show without the pilot asking: a device whose primary pointer
 * is coarse (a finger) or that reports touch points. `saved` is the pilot's choice from an earlier
 * visit, which wins when there is one.
 */
export function touchUiDefault(env: {
  coarsePointer: boolean;
  maxTouchPoints: number;
  saved?: boolean | undefined;
}): boolean {
  if (env.saved !== undefined) return env.saved;
  // `maxTouchPoints` alone would also switch it on for a laptop with a touchscreen, whose keyboard
  // would then stop flying: those pilots switch it on by hand.
  return env.coarsePointer;
}

/** The parts of a browser `Document` and `Navigator` used to keep the screen on in full screen. */
export interface ScreenApis {
  requestFullscreen?: () => Promise<void>;
  wakeLock?: { request: (type: "screen") => Promise<{ release: () => Promise<void> }> };
}

/**
 * Asks for full screen and a screen wake lock. Both need a user gesture and neither exists
 * everywhere (iPhone Safari has no full screen for pages): each failure is swallowed, the flight
 * works without. Returns what was granted.
 */
export async function requestImmersive(
  apis: ScreenApis,
): Promise<{ fullscreen: boolean; wakeLock: boolean }> {
  let fullscreen = false;
  let wakeLock = false;
  try {
    if (apis.requestFullscreen !== undefined) {
      await apis.requestFullscreen();
      fullscreen = true;
    }
  } catch {
    // Refused or unsupported: fly in the window.
  }
  try {
    if (apis.wakeLock !== undefined) {
      await apis.wakeLock.request("screen");
      wakeLock = true;
    }
  } catch {
    // Refused (battery saver, hidden page) or unsupported: the screen may dim.
  }
  return { fullscreen, wakeLock };
}
