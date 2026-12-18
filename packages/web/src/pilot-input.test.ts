import { NEUTRAL_PILOT, parseMessage } from "@drone-sim/protocol";
import { describe, expect, test } from "vitest";
import {
  BEGINNER_MAPPING,
  BUTTON,
  DEADZONE,
  deadzone,
  type GamepadLike,
  gamepadSticks,
  KEY_THROTTLE_RATE,
  keyboardSticks,
  keyboardThrottle,
  MAPPING,
  ownsKey,
  PilotController,
  PilotMessageFactory,
  PLANE_MAPPING,
  THROTTLE_HOLD,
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

/** The input of a read that must produce one; `dtS` since the last read (default: none). */
function fly(c: PilotController, pads: readonly (GamepadLike | null)[], dtS = 0) {
  const input = c.read(pads, dtS);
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
  test("no key: centred, and the throttle as given", () => {
    expect(keyboardSticks(new Set(), 0.3)).toEqual({ roll: 0, pitch: 0, yaw: 0, throttle: 0.3 });
  });

  test("each key moves its own stick the right way", () => {
    expect(keyboardSticks(new Set(["KeyD"]), 0).yaw).toBe(0.5);
    expect(keyboardSticks(new Set(["KeyA"]), 0).yaw).toBe(-0.5);
    expect(keyboardSticks(new Set(["ArrowUp"]), 0).pitch).toBe(-0.5);
    expect(keyboardSticks(new Set(["ArrowDown"]), 0).pitch).toBe(0.5);
    expect(keyboardSticks(new Set(["ArrowRight"]), 0).roll).toBe(0.5);
    expect(keyboardSticks(new Set(["ArrowLeft"]), 0).roll).toBe(-0.5);
  });

  test("the throttle moves while W or S is held, stays put otherwise, within 0..1", () => {
    // Hand calculation: 0.5 per second for 0.4 s is 0.2.
    expect(keyboardThrottle(0.3, new Set(["KeyW"]), 0.4)).toBeCloseTo(0.5, 12);
    expect(keyboardThrottle(0.3, new Set(["KeyS"]), 0.4)).toBeCloseTo(0.1, 12);
    expect(keyboardThrottle(0.3, new Set(), 10)).toBe(0.3);
    expect(keyboardThrottle(0.3, new Set(["KeyW", "KeyS"]), 1)).toBe(0.3);
    expect(keyboardThrottle(0.9, new Set(["KeyW"]), 1)).toBe(1);
    expect(keyboardThrottle(0.1, new Set(["KeyS"]), 1)).toBe(0);
    expect(keyboardThrottle(0.3, new Set(["KeyW"]), -1)).toBe(0.3);
    expect(KEY_THROTTLE_RATE).toBe(0.5);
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
    expect(fly(c, []).throttle).toBe(0);
    expect(c.keyDown("Enter")).toBe(true);
    expect(c.keyDown("Digit2")).toBe(true);
    expect(c.keyDown("KeyW")).toBe(true);
    expect(c.keyDown("KeyQ")).toBe(false);
    const p = fly(c, [], 1.5);
    expect(c.source).toBe("keyboard");
    expect(p).toEqual({ ...NEUTRAL_PILOT, throttle: 0.75, buttons: { arm: true, mode: 1 } });
    // W let go: the throttle stays where it is.
    c.keyUp("KeyW");
    expect(fly(c, [null], 1).throttle).toBe(0.75);
    // Space: back to the centre, which holds the height.
    expect(c.keyDown("Space")).toBe(true);
    expect(fly(c, []).throttle).toBe(THROTTLE_HOLD);
    c.keyDown("Backspace");
    expect(fly(c, []).buttons.arm).toBe(false);
  });

  test("resetSwitches: disarmed, first mode, throttle low", () => {
    const c = new PilotController();
    c.keyDown("Enter");
    c.keyDown("Digit3");
    c.keyDown("Space");
    c.resetSwitches();
    expect(fly(c, [])).toEqual(NEUTRAL_PILOT);
  });

  test("C and R belong to the page too", () => {
    const c = new PilotController();
    expect(c.keyDown("KeyC")).toBe(true);
    expect(c.keyDown("KeyR")).toBe(true);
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
    c.keyDown("Space");
    expect(fly(c, []).throttle).toBe(0.5);
    expect(c.source).toBe("keyboard");
  });

  test("losing the window's focus releases the keys: the throttle stops moving", () => {
    const c = new PilotController();
    c.keyDown("KeyW");
    expect(fly(c, [], 0.2).throttle).toBeCloseTo(0.1, 12);
    c.releaseKeys();
    expect(fly(c, [], 5).throttle).toBeCloseTo(0.1, 12);
  });

  test("the page's own arm and mode buttons flip the same switches", () => {
    const c = new PilotController();
    c.setArmed(true);
    c.setMode(2);
    expect(fly(c, []).buttons).toEqual({ arm: true, mode: 2 });
  });

  test("the firmware disarming by itself takes the switch down, so Enter is a fresh edge", () => {
    const c = new PilotController();
    c.keyDown("Enter");
    c.setFirmwareArmed(true);
    expect(fly(c, [], 0.04).buttons.arm).toBe(true);
    c.setFirmwareArmed(false); // landed: ArduPilot disarmed
    expect(fly(c, [], 0.04).buttons.arm).toBe(false);
    c.keyUp("Enter");
    c.keyDown("Enter");
    expect(fly(c, [], 0.04).buttons.arm).toBe(true);
  });

  test("arming again while the firmware stayed disarmed drops the switch for the debounce first", () => {
    const c = new PilotController();
    c.keyDown("Enter"); // refused: pre-arm checks not passed yet
    expect(fly(c, [], 0.5).buttons.arm).toBe(true);
    expect(fly(c, [], 0.5).buttons.arm).toBe(true); // up for 1 s = ARM_RETRY_AFTER_S
    c.keyDown("Enter");
    // Low for ARM_PULSE_LOW_S = 0.3 s (> ArduPilot's 200 ms debounce), then up again.
    expect(fly(c, [], 0.15).buttons.arm).toBe(false);
    expect(fly(c, [], 0.15).buttons.arm).toBe(false);
    expect(fly(c, [], 0.15).buttons.arm).toBe(true);
  });

  test("no pulse while the firmware is armed, nor right after the first press", () => {
    const armed = new PilotController();
    armed.setArmed(true);
    armed.setFirmwareArmed(true);
    expect(fly(armed, [], 2).buttons.arm).toBe(true);
    armed.setArmed(true); // a low switch would disarm in flight (ARMDISARM)
    expect(fly(armed, [], 0.04).buttons.arm).toBe(true);

    const quick = new PilotController();
    quick.setArmed(true);
    expect(fly(quick, [], 0.2).buttons.arm).toBe(true);
    quick.setArmed(true); // the first edge may still be on its way
    expect(fly(quick, [], 0.04).buttons.arm).toBe(true);
  });

  test("Start on a gamepad re-arms the same way", () => {
    const c = new PilotController();
    expect(fly(c, [pad([0, 0, 0, 0], [BUTTON.start])], 1).buttons.arm).toBe(true);
    expect(fly(c, [pad([0, 0, 0, 0])], 1).buttons.arm).toBe(true);
    expect(fly(c, [pad([0, 0, 0, 0], [BUTTON.start])], 0.1).buttons.arm).toBe(false);
  });

  test("ownsKey: the flight keys, not the browser's", () => {
    expect(ownsKey("ArrowUp")).toBe(true);
    expect(ownsKey("Space")).toBe(true);
    expect(ownsKey("KeyR")).toBe(true);
    expect(ownsKey("F5")).toBe(false);
    expect(ownsKey("Tab")).toBe(false);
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
  expect(MAPPING.map((r) => r.control).join(" ")).toMatch(
    /Arm.*Disarm.*Throttle.*Hold height.*Yaw.*Pitch.*Roll.*QHOVER.*QLOITER.*QLAND.*Camera.*Reset/,
  );
});

describe("beginner mode (#32)", () => {
  const down = (c: PilotController, ...codes: string[]) => {
    for (const code of codes) c.keyDown(code);
  };

  test("W and S climb and descend, and the throttle springs back to the hold position", () => {
    const c = new PilotController();
    c.beginner = true;
    expect(fly(c, [], 0.02).throttle).toBe(THROTTLE_HOLD);
    down(c, "KeyW");
    // Hand calculation: hold 0.5 + 0.25 up.
    expect(fly(c, [], 0.02).throttle).toBeCloseTo(0.75, 12);
    expect(c.manualClimb).toBe(1);
    c.keyUp("KeyW");
    expect(fly(c, [], 0.02).throttle).toBe(0.5);
    down(c, "KeyS");
    expect(fly(c, [], 0.02).throttle).toBeCloseTo(0.35, 12);
    expect(c.manualClimb).toBe(-1);
    c.keyUp("KeyS");
    expect(fly(c, [], 5).throttle).toBe(0.5);
  });

  test("the assist's climb fills in until the pilot pushes", () => {
    const c = new PilotController();
    c.beginner = true;
    c.assistThrottle = 0.7;
    expect(fly(c, [], 0.02).throttle).toBe(0.7);
    down(c, "KeyS");
    expect(fly(c, [], 0.02).throttle).toBeCloseTo(0.35, 12);
    c.keyUp("KeyS");
    c.assistThrottle = undefined;
    expect(fly(c, [], 0.02).throttle).toBe(0.5);
  });

  test("the left touch stick climbs with its vertical travel", () => {
    const c = new PilotController();
    c.beginner = true;
    const touch = { roll: 0, pitch: 0, yaw: 0.3, throttle: 0.9, lift: -1, active: true };
    const input = c.read([], 0.02, touch);
    expect(input?.throttle).toBeCloseTo(0.35, 12);
    expect(input?.yaw).toBe(0.3);
    expect(c.read([], 0.02, { ...touch, lift: 0 })?.throttle).toBe(0.5);
  });

  test("arrows and A/D fly as before; the arm and mode keys do nothing", () => {
    const c = new PilotController();
    c.beginner = true;
    down(c, "Enter", "Digit3", "ArrowUp", "KeyD");
    const input = fly(c, [], 0.02);
    expect(input.buttons).toEqual({ arm: false, mode: 0 });
    expect(input.pitch).toBe(-0.5);
    expect(input.yaw).toBe(0.5);
    // Not beginner: the same keys work.
    const adv = new PilotController();
    down(adv, "Enter", "Digit3");
    expect(fly(adv, [], 0.02).buttons).toEqual({ arm: true, mode: 2 });
  });

  test("plane flight: W and S are the speed around the cruise throttle, the arrows are the stick (#37)", () => {
    const c = new PilotController();
    c.beginner = true;
    c.planeFlight = true;
    expect(fly(c, [], 0.02).throttle).toBe(0.5);
    down(c, "KeyW");
    expect(fly(c, [], 0.02).throttle).toBeCloseTo(0.7, 12);
    c.keyUp("KeyW");
    down(c, "KeyS");
    expect(fly(c, [], 0.02).throttle).toBeCloseTo(0.3, 12);
    c.keyUp("KeyS");
    // Left/right bank, up pushes the nose down (dive), down pulls it up (climb).
    down(c, "ArrowLeft", "ArrowUp");
    expect(fly(c, [], 0.02)).toMatchObject({ roll: -0.5, pitch: -0.5 });
    c.keyUp("ArrowLeft");
    c.keyUp("ArrowUp");
    down(c, "ArrowDown");
    expect(fly(c, [], 0.02).pitch).toBe(0.5);
  });

  test("F and H are the page's keys; the plane key list names the controls", () => {
    expect(ownsKey("KeyF")).toBe(true);
    expect(ownsKey("KeyH")).toBe(true);
    expect(BEGINNER_MAPPING.map((r) => r.keyboard)).toEqual(expect.arrayContaining(["F", "H"]));
    const text = PLANE_MAPPING.map((r) => r.control).join(" | ");
    expect(text).toMatch(/hover.*Land.*Steer.*Dive \/ climb.*Speed/i);
    expect(text).not.toMatch(/QHOVER|CRUISE|throttle/i);
  });

  test("T and L are the page's keys; the beginner key list names them", () => {
    expect(ownsKey("KeyT")).toBe(true);
    expect(ownsKey("KeyL")).toBe(true);
    const text = BEGINNER_MAPPING.map((r) => r.control).join(" | ");
    expect(text).toMatch(/Take off.*Land.*Up \/ down.*Turn.*forward.*left \/ right/);
    expect(text).not.toMatch(/QHOVER|QLOITER|arm|throttle/i);
  });
});
