import { describe, expect, test } from "vitest";
import { PilotController } from "./pilot-input.js";
import {
  requestImmersive,
  STICK_RADIUS_PX,
  stickOffset,
  TouchSticks,
  throttleAfterDrag,
  touchUiDefault,
} from "./touch-sticks.js";

const R = STICK_RADIUS_PX;

describe("stickOffset", () => {
  test("a fraction of the radius, clamped to ±1", () => {
    // Hand calculation: 35 px of a 70 px radius is 0.5.
    expect(stickOffset(35)).toBeCloseTo(0.5, 12);
    expect(stickOffset(-35)).toBeCloseTo(-0.5, 12);
    expect(stickOffset(R)).toBe(1);
    expect(stickOffset(10 * R)).toBe(1);
    expect(stickOffset(-10 * R)).toBe(-1);
    expect(stickOffset(Number.NaN)).toBe(0);
  });
});

describe("throttleAfterDrag", () => {
  test("up raises, down lowers; two radii of travel cover the whole range", () => {
    // Hand calculation: a finger R up from 0.5 adds R / (2R) = 0.5.
    expect(throttleAfterDrag(0, -2 * R)).toBe(1);
    expect(throttleAfterDrag(0.5, -R)).toBe(1);
    expect(throttleAfterDrag(0.25, -R)).toBeCloseTo(0.75, 12);
    expect(throttleAfterDrag(0.5, R)).toBe(0);
    expect(throttleAfterDrag(0.5, 0)).toBe(0.5);
  });

  test("clamped to 0..1, and a broken position changes nothing", () => {
    expect(throttleAfterDrag(0.9, -1000)).toBe(1);
    expect(throttleAfterDrag(0.1, 1000)).toBe(0);
    expect(throttleAfterDrag(0.3, Number.NaN)).toBe(0.3);
  });
});

describe("TouchSticks", () => {
  test("nothing touched: neutral sticks, throttle low", () => {
    const t = new TouchSticks();
    expect(t.value()).toEqual({ roll: 0, pitch: 0, yaw: 0, throttle: 0, lift: 0 });
    expect(t.active).toBe(false);
  });

  test("right stick: roll right, pitch forward (finger up) is -1, dead zone inside", () => {
    const t = new TouchSticks();
    expect(t.grab("right", 1, 600, 300)).toBe(true);
    t.move(1, 600 + 0.05 * R, 300 - 0.05 * R);
    expect(t.value()).toMatchObject({ roll: 0, pitch: 0 });
    t.move(1, 600 + R, 300 - R);
    expect(t.value()).toMatchObject({ roll: 1, pitch: -1 });
    // Hand calculation: half the radius is 0.5, past the 0.1 dead zone: (0.5 - 0.1) / 0.9.
    t.move(1, 600 + 0.5 * R, 300 + 0.5 * R);
    expect(t.value().roll).toBeCloseTo(0.4 / 0.9, 12);
    expect(t.value().pitch).toBeCloseTo(0.4 / 0.9, 12);
  });

  test("a finger sliding far off the stick keeps controlling it, clamped", () => {
    const t = new TouchSticks();
    t.grab("right", 7, 600, 300);
    t.move(7, 5000, -5000);
    expect(t.value()).toMatchObject({ roll: 1, pitch: -1 });
    expect(t.active).toBe(true);
  });

  test("left stick: yaw springs back, throttle stays where the finger left it", () => {
    const t = new TouchSticks();
    t.grab("left", 1, 100, 300);
    t.move(1, 100 + R, 300 - R);
    // R up from 0 is 0.5 of the throttle.
    expect(t.value()).toEqual({ roll: 0, pitch: 0, yaw: 1, throttle: 0.5, lift: 1 });
    t.release(1);
    expect(t.value()).toEqual({ roll: 0, pitch: 0, yaw: 0, throttle: 0.5, lift: 0 });
    expect(t.active).toBe(false);
  });

  test("beginner: the left stick's vertical travel is lift (up positive) and springs back (#32)", () => {
    const t = new TouchSticks();
    t.sprung = true;
    t.grab("left", 1, 100, 300);
    t.move(1, 100, 300 - R / 2);
    // Half way up, past the dead zone (0.1): (0.5 - 0.1) / 0.9.
    expect(t.value().lift).toBeCloseTo(0.4 / 0.9, 12);
    t.move(1, 100, 300 + R);
    expect(t.value().lift).toBe(-1);
    // The knob follows the finger instead of showing a throttle level.
    expect(t.knob("left")).toEqual({ x: 0, y: 1 });
    expect(t.baseCentre("left")).toEqual({ x: 100, y: 300 });
    t.release(1);
    expect(t.value().lift).toBe(0);
    expect(t.knob("left")).toEqual({ x: 0, y: 0 });
  });

  test("a new touch on the left stick does not make the throttle jump", () => {
    const t = new TouchSticks();
    t.grab("left", 1, 100, 300);
    t.move(1, 100, 300 - R);
    t.release(1);
    const held = t.value().throttle;
    // Lands somewhere else on the screen: still the same throttle, then moves relative to it.
    t.grab("left", 2, 90, 100);
    expect(t.value().throttle).toBe(held);
    t.move(2, 90, 100 - R);
    expect(t.value().throttle).toBeCloseTo(Math.min(1, held + 0.5), 12);
  });

  test("both sticks work at the same time, each with its own finger", () => {
    const t = new TouchSticks();
    t.grab("left", 1, 100, 300);
    t.grab("right", 2, 700, 300);
    t.move(1, 100 - R, 300 - 2 * R);
    t.move(2, 700 + R, 300);
    expect(t.value()).toEqual({ roll: 1, pitch: 0, yaw: -1, throttle: 1, lift: 1 });
    // The right finger lifts: the left one still flies.
    t.release(2);
    expect(t.value()).toEqual({ roll: 0, pitch: 0, yaw: -1, throttle: 1, lift: 1 });
    expect(t.fingerOn("left")).toBe(1);
    expect(t.fingerOn("right")).toBeUndefined();
  });

  test("a second finger on a stick that has one is ignored; moves of strangers too", () => {
    const t = new TouchSticks();
    expect(t.grab("right", 1, 700, 300)).toBe(true);
    expect(t.grab("right", 2, 650, 300)).toBe(false);
    t.move(2, 800, 0);
    t.move(99, 800, 0);
    expect(t.value()).toMatchObject({ roll: 0, pitch: 0 });
  });

  test("cancel (hidden tab, rotation, pointercancel): neutral sticks, throttle stays", () => {
    const t = new TouchSticks();
    t.grab("left", 1, 100, 300);
    t.grab("right", 2, 700, 300);
    t.move(1, 100 + R, 300 - R);
    t.move(2, 700 - R, 300 + R);
    t.releaseAll();
    expect(t.value()).toEqual({ roll: 0, pitch: 0, yaw: 0, throttle: 0.5, lift: 0 });
    expect(t.active).toBe(false);
    t.resetThrottle();
    expect(t.value().throttle).toBe(0);
  });

  test("knobs: right shows the offset, left shows the throttle in height", () => {
    const t = new TouchSticks();
    expect(t.knob("left")).toEqual({ x: 0, y: 1 });
    t.grab("left", 1, 100, 300);
    t.move(1, 100 + 0.5 * R, 300 - 2 * R);
    expect(t.knob("left")).toEqual({ x: 0.5, y: -1 });
    t.grab("right", 2, 700, 300);
    t.move(2, 700 - 0.5 * R, 300 + 0.5 * R);
    expect(t.knob("right")).toEqual({ x: -0.5, y: 0.5 });
    expect(t.baseCentre("right")).toEqual({ x: 700, y: 300 });
    // The left base is placed so that the knob sits under the finger: finger at y = 300 - 2R.
    const base = t.baseCentre("left");
    expect(base?.x).toBe(100);
    expect((base?.y ?? 0) + t.knob("left").y * R).toBeCloseTo(300 - R, 9);
    t.releaseAll();
    expect(t.baseCentre("left")).toBeUndefined();
  });
});

describe("the touch sticks as pilot input", () => {
  test("PilotController flies on them when switched on and there is no gamepad", () => {
    const c = new PilotController();
    const t = new TouchSticks();
    t.grab("left", 1, 100, 300);
    t.move(1, 100, 300 - R);
    const input = c.read([], 0.02, { ...t.value(), active: t.active });
    expect(c.source).toBe("touch");
    expect(input).toMatchObject({ roll: 0, pitch: 0, yaw: 0, throttle: 0.5 });
  });

  test("a gamepad wins over the touch sticks", () => {
    const c = new PilotController();
    const pad = {
      mapping: "standard",
      connected: true,
      axes: [0, 0, 0, 0],
      buttons: [],
    };
    c.read([pad], 0.02, { roll: 1, pitch: 1, yaw: 1, throttle: 1, active: true });
    expect(c.source).toBe("gamepad");
  });

  test("after a lost gamepad nothing is sent until a finger lands on a stick", () => {
    const c = new PilotController();
    const pad = { mapping: "standard", connected: true, axes: [0, 0, 0, 0], buttons: [] };
    const idle = { roll: 0, pitch: 0, yaw: 0, throttle: 0, active: false };
    c.read([pad], 0.02, idle);
    expect(c.read([], 0.02, idle)).toBeUndefined();
    expect(c.read([], 0.02, { ...idle, active: true })).toBeDefined();
    expect(c.source).toBe("touch");
  });

  test("the arm and mode switches are the same as for the other inputs", () => {
    const c = new PilotController();
    const idle = { roll: 0, pitch: 0, yaw: 0, throttle: 0, active: false };
    c.setArmed(true);
    c.setMode(2);
    expect(c.read([], 0.02, idle)?.buttons).toEqual({ arm: true, mode: 2 });
  });
});

describe("touchUiDefault", () => {
  test("on for a coarse pointer or touch points, off for a mouse, the saved choice wins", () => {
    expect(touchUiDefault({ coarsePointer: true, maxTouchPoints: 5 })).toBe(true);
    // A touchscreen laptop (fine primary pointer) keeps the keyboard.
    expect(touchUiDefault({ coarsePointer: false, maxTouchPoints: 2 })).toBe(false);
    expect(touchUiDefault({ coarsePointer: false, maxTouchPoints: 0 })).toBe(false);
    expect(touchUiDefault({ coarsePointer: true, maxTouchPoints: 5, saved: false })).toBe(false);
    expect(touchUiDefault({ coarsePointer: false, maxTouchPoints: 0, saved: true })).toBe(true);
  });
});

describe("requestImmersive", () => {
  test("asks for both and reports what was granted", async () => {
    const calls: string[] = [];
    const granted = await requestImmersive({
      requestFullscreen: async () => void calls.push("fullscreen"),
      wakeLock: {
        request: async (type) => {
          calls.push(type);
          return { release: async () => {} };
        },
      },
    });
    expect(granted).toEqual({ fullscreen: true, wakeLock: true });
    expect(calls).toEqual(["fullscreen", "screen"]);
  });

  test("degrades quietly when unsupported or refused", async () => {
    expect(await requestImmersive({})).toEqual({ fullscreen: false, wakeLock: false });
    const granted = await requestImmersive({
      requestFullscreen: () => Promise.reject(new Error("not allowed")),
      wakeLock: { request: () => Promise.reject(new Error("battery saver")) },
    });
    expect(granted).toEqual({ fullscreen: false, wakeLock: false });
  });
});
