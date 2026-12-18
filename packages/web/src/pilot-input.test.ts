import { NEUTRAL_PILOT, parseMessage } from "@drone-sim/protocol";
import { describe, expect, test } from "vitest";
import {
  BUTTON,
  DEADZONE,
  deadzone,
  type GamepadLike,
  gamepadSticks,
  keyboardSticks,
  MAPPING,
  PilotController,
  PilotMessageFactory,
} from "./pilot-input.js";

/** A mocked standard gamepad: sticks (lx, ly, rx, ry) and the indices of the buttons held. */
function pad(axes: [number, number, number, number], pressed: number[] = []): GamepadLike {
  return {
    mapping: "standard",
    connected: true,
    axes,
    buttons: Array.from({ length: 17 }, (_, i) => ({ pressed: pressed.includes(i) })),
  };
}

/** The input of a read that must produce one. */
function fly(c: PilotController, pads: readonly (GamepadLike | null)[]) {
  const input = c.read(pads);
  if (input === undefined) throw new Error("no pilot input");
  return input;
}

describe("deadzone", () => {
  test("zero inside, rescaled outside so full travel is still 1", () => {
    expect(deadzone(0.05)).toBe(0);
    expect(deadzone(-DEADZONE)).toBe(0);
    expect(deadzone(1)).toBe(1);
    expect(deadzone(-1)).toBe(-1);
    // Hand calculation: (0.55 - 0.1) / (1 - 0.1) = 0.5
    expect(deadzone(0.55)).toBeCloseTo(0.5, 12);
    expect(deadzone(-0.55)).toBeCloseTo(-0.5, 12);
    expect(deadzone(Number.NaN)).toBe(0);
  });
});

describe("gamepad sticks", () => {
  test("centred sticks: hold height (throttle 0.5), nothing else", () => {
    expect(gamepadSticks(pad([0, 0, 0, 0]))).toEqual({ roll: 0, pitch: 0, yaw: 0, throttle: 0.5 });
  });

  test("left stick: up is full throttle, down is zero, right is yaw right", () => {
    expect(gamepadSticks(pad([0, -1, 0, 0])).throttle).toBe(1);
    expect(gamepadSticks(pad([0, 1, 0, 0])).throttle).toBe(0);
    expect(gamepadSticks(pad([1, 0, 0, 0])).yaw).toBe(1);
  });

  test("right stick: up is pitch forward (-1), right is roll right", () => {
    const s = gamepadSticks(pad([0, 0, 1, -1]));
    expect(s.roll).toBe(1);
    expect(s.pitch).toBe(-1);
  });
});

describe("keyboard sticks", () => {
  test("no key: centred, throttle 0.5", () => {
    expect(keyboardSticks(new Set())).toEqual({ roll: 0, pitch: 0, yaw: 0, throttle: 0.5 });
  });

  test("each key moves its own stick the right way; opposite keys cancel", () => {
    expect(keyboardSticks(new Set(["KeyW"])).throttle).toBe(0.75);
    expect(keyboardSticks(new Set(["KeyS"])).throttle).toBe(0.25);
    expect(keyboardSticks(new Set(["KeyD"])).yaw).toBe(0.5);
    expect(keyboardSticks(new Set(["KeyA"])).yaw).toBe(-0.5);
    expect(keyboardSticks(new Set(["ArrowUp"])).pitch).toBe(-0.5);
    expect(keyboardSticks(new Set(["ArrowDown"])).pitch).toBe(0.5);
    expect(keyboardSticks(new Set(["ArrowRight"])).roll).toBe(0.5);
    expect(keyboardSticks(new Set(["ArrowLeft"])).roll).toBe(-0.5);
    expect(keyboardSticks(new Set(["KeyW", "KeyS"])).throttle).toBe(0.5);
  });
});

describe("PilotController", () => {
  test("a gamepad flies: sticks, then Start arms and X, Y, B pick the mode, Back disarms", () => {
    const c = new PilotController();
    expect(fly(c, [pad([0, 0, 0, 0])])).toEqual({
      ...NEUTRAL_PILOT,
      throttle: 0.5,
      buttons: { arm: false, mode: 0 },
    });
    expect(c.source).toBe("gamepad");
    expect(fly(c, [pad([0, 0, 0, 0], [BUTTON.start])]).buttons.arm).toBe(true);
    // The switch stays where the press put it after the button is released.
    expect(fly(c, [pad([0, 0, 0, 0])]).buttons.arm).toBe(true);
    expect(fly(c, [pad([0, 0, 0, 0], [BUTTON.y])]).buttons.mode).toBe(1);
    expect(fly(c, [pad([0, 0, 0, 0])]).buttons.mode).toBe(1);
    expect(fly(c, [pad([0, 0, 0, 0], [BUTTON.b])]).buttons.mode).toBe(2);
    expect(fly(c, [pad([0, 0, 0, 0], [BUTTON.x])]).buttons.mode).toBe(0);
    const off = fly(c, [pad([0, 0, 0, 0], [BUTTON.back])]);
    expect(off.buttons.arm).toBe(false);
  });

  test("buttons act on the press: holding Start after Back does not re-arm", () => {
    const c = new PilotController();
    fly(c, [pad([0, 0, 0, 0], [BUTTON.start])]);
    fly(c, [pad([0, 0, 0, 0], [BUTTON.start, BUTTON.back])]);
    // Start is still held, Back went down: disarmed, and holding Start changes nothing.
    expect(fly(c, [pad([0, 0, 0, 0], [BUTTON.start, BUTTON.back])]).buttons.arm).toBe(false);
  });

  test("no gamepad: the keyboard flies, with Enter, Backspace and 1/2/3 as switches", () => {
    const c = new PilotController();
    expect(c.keyDown("Enter")).toBe(true);
    expect(c.keyDown("Digit2")).toBe(true);
    expect(c.keyDown("KeyW")).toBe(true);
    expect(c.keyDown("KeyQ")).toBe(false);
    const p = fly(c, []);
    expect(c.source).toBe("keyboard");
    expect(p).toEqual({ ...NEUTRAL_PILOT, throttle: 0.75, buttons: { arm: true, mode: 1 } });
    c.keyUp("KeyW");
    expect(fly(c, [null]).throttle).toBe(0.5);
    c.keyDown("Backspace");
    expect(fly(c, []).buttons.arm).toBe(false);
  });

  test("a gamepad that never flew, or a non-standard one, is ignored: the keyboard flies", () => {
    const c = new PilotController();
    c.keyDown("ArrowRight");
    const unplugged = { ...pad([1, 1, 1, 1]), connected: false };
    expect(fly(c, [unplugged]).roll).toBe(0.5);
    expect(c.source).toBe("keyboard");
    const odd = { ...pad([1, 1, 1, 1]), mapping: "" };
    expect(fly(c, [odd]).roll).toBe(0.5);
  });

  test("a gamepad that was flying and goes away: no input at all, until it is back or a key is pressed", () => {
    const c = new PilotController();
    expect(fly(c, [pad([0, -1, 0, 0])]).throttle).toBe(1);
    const gone = { ...pad([0, -1, 0, 0]), connected: false };
    // Not a neutral input (that would hold the hover): nothing, so the host's failsafe takes over.
    expect(c.read([gone])).toBeUndefined();
    expect(c.read([])).toBeUndefined();
    expect(c.read([null])).toBeUndefined();
    // The gamepad comes back.
    expect(fly(c, [pad([0, 0, 0, 0])]).throttle).toBe(0.5);
    expect(c.read([])).toBeUndefined();
    // The pilot takes the keyboard on purpose.
    c.keyDown("KeyW");
    expect(fly(c, []).throttle).toBe(0.75);
    expect(c.source).toBe("keyboard");
  });

  test("losing the window's focus releases the keys", () => {
    const c = new PilotController();
    c.keyDown("KeyW");
    c.releaseKeys();
    expect(fly(c, []).throttle).toBe(0.5);
  });

  test("the page's own arm and mode buttons flip the same switches", () => {
    const c = new PilotController();
    c.setArmed(true);
    c.setMode(2);
    expect(fly(c, []).buttons).toEqual({ arm: true, mode: 2 });
  });
});

describe("PilotMessageFactory", () => {
  test("numbers the messages and makes valid protocol v1 pilot messages", () => {
    const f = new PilotMessageFactory();
    const input = { ...NEUTRAL_PILOT, roll: 0.25, buttons: { arm: true, mode: 1 } };
    const a = parseMessage(f.next(input));
    const b = parseMessage(f.next(input));
    expect(a).toEqual({ v: 1, type: "pilot", seq: 1, ...input });
    expect(b).toMatchObject({ seq: 2 });
  });

  test("never puts a failsafe flag on the wire", () => {
    const f = new PilotMessageFactory();
    expect(f.next({ ...NEUTRAL_PILOT, failsafe: true })).not.toContain("failsafe");
  });
});

test("the mapping table names every control", () => {
  expect(MAPPING.map((r) => r.control).join(" ")).toMatch(/Arm.*Disarm.*QHOVER.*QLOITER/);
});
