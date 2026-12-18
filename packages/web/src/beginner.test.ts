import { describe, expect, test } from "vitest";
import {
  ARM_RETRY_S,
  type AssistObservation,
  CLIMB_THROTTLE,
  climbThrottle,
  FlightAssist,
  HOVER_MODE_NAME,
  HOVER_MODE_SWITCH,
  LANDED_DISARM_AFTER_S,
  MANUAL_DOWN_THROTTLE,
  MANUAL_UP_THROTTLE,
  MODE_SWITCH,
  manualThrottle,
  START_TIMEOUT_S,
  TAKEOFF_HEIGHT_M,
  THROTTLE_HOLD,
} from "./beginner.js";

const ground: AssistObservation = {
  flying: true,
  readyToArm: true,
  armed: false,
  mode: "QHOVER",
  heightM: 0,
  manualClimb: 0,
};
const obs = (o: Partial<AssistObservation>): AssistObservation => ({ ...ground, ...o });
const airborne = (heightM: number, o: Partial<AssistObservation> = {}) =>
  obs({ armed: true, mode: HOVER_MODE_NAME, heightM, ...o });

describe("manual throttle", () => {
  test("released is the hold position, up and down move it from there (hand calculation)", () => {
    expect(manualThrottle(0)).toBe(THROTTLE_HOLD);
    expect(manualThrottle(1)).toBeCloseTo(0.5 + 0.25, 12);
    expect(manualThrottle(-1)).toBeCloseTo(0.5 - 0.15, 12);
    expect(manualThrottle(0.5)).toBeCloseTo(0.5 + 0.125, 12);
    expect(manualThrottle(5)).toBeCloseTo(0.75, 12);
    expect(manualThrottle(-5)).toBeCloseTo(0.35, 12);
    expect(MANUAL_UP_THROTTLE).toBe(0.25);
    expect(MANUAL_DOWN_THROTTLE).toBe(0.15);
  });
});

describe("automatic climb throttle", () => {
  test("full climb far below the target, easing to the hold position at it", () => {
    expect(climbThrottle(0)).toBeCloseTo(0.5 + CLIMB_THROTTLE, 12);
    expect(climbThrottle(TAKEOFF_HEIGHT_M - 1.5)).toBeCloseTo(0.75, 12);
    // 0.75 m below the target is half way through the 1.5 m ease: half the climb throttle.
    expect(climbThrottle(TAKEOFF_HEIGHT_M - 0.75)).toBeCloseTo(0.5 + 0.125, 12);
    expect(climbThrottle(TAKEOFF_HEIGHT_M)).toBeCloseTo(0.5, 12);
    expect(climbThrottle(TAKEOFF_HEIGHT_M + 2)).toBeCloseTo(0.5, 12);
  });
});

describe("FlightAssist", () => {
  test("starts idle, says it is ready and ignores Land", () => {
    const a = new FlightAssist();
    expect(a.phase).toBe("idle");
    a.land();
    expect(a.phase).toBe("idle");
    expect(a.text(ground)).toBe("Ready. Press T to take off.");
    expect(a.text(obs({ readyToArm: false }))).toBe("Getting ready... almost there.");
    expect(a.update(ground, 0.02)).toEqual({});
  });

  test("take off: arm and mode, then climb, then hover at about 3 m", () => {
    const a = new FlightAssist();
    a.takeOff();
    expect(a.phase).toBe("starting");
    expect(a.text(ground)).toBe("Starting motors...");
    // Asks for the hover mode every tick, and for the arm switch once: asking again makes the
    // controller pulse the switch, and a pulse just after the firmware armed disarms it again.
    expect(a.update(ground, 0.02)).toEqual({ arm: true, modeSwitch: HOVER_MODE_SWITCH });
    expect(a.update(ground, 0.02)).toEqual({ modeSwitch: HOVER_MODE_SWITCH });
    expect(a.update(ground, 1)).toEqual({ modeSwitch: HOVER_MODE_SWITCH });
    // The throttle stick is down while the motors start (the firmware refuses to arm otherwise).
    expect(a.throttle(0)).toBe(0);
    // Not armed after ARM_RETRY_S: asks again (one more rising edge).
    expect(a.update(ground, ARM_RETRY_S)).toEqual({ arm: true, modeSwitch: HOVER_MODE_SWITCH });
    expect(a.update(ground, 0.02).arm).toBeUndefined();
    // Armed but still in the old mode: waits, still asking for the mode.
    expect(a.update(obs({ armed: true, mode: "QHOVER" }), 0.02)).toEqual({
      modeSwitch: HOVER_MODE_SWITCH,
    });
    expect(a.phase).toBe("starting");
    // Armed in the hover mode: climbing.
    a.update(airborne(0.1), 0.02);
    expect(a.phase).toBe("climbing");
    expect(a.text(ground)).toBe("Climbing...");
    expect(a.throttle(0.1)).toBeCloseTo(0.75, 12);
    expect(a.throttle(2.5)).toBeCloseTo(0.5 + 0.25 * (0.5 / 1.5), 12);
    a.update(airborne(2.5), 0.02);
    expect(a.phase).toBe("climbing");
    a.update(airborne(2.9), 0.02);
    expect(a.phase).toBe("hovering");
    expect(a.text(ground)).toBe("Hovering. Use the arrow keys to fly");
    expect(a.throttle(3)).toBeUndefined();
  });

  test("it waits for the flight controller before arming", () => {
    const a = new FlightAssist();
    a.takeOff();
    const notReady = obs({ readyToArm: false });
    expect(a.update(notReady, 0.02).arm).toBeUndefined();
    expect(a.text(notReady)).toBe("Getting ready... almost there.");
    // However long it takes, the time-out only runs once it is ready.
    for (let i = 0; i < 100; i++) a.update(notReady, 1);
    expect(a.phase).toBe("starting");
    expect(a.update(ground, 0.02).arm).toBe(true);
  });

  test("it gives up when the motors do not start", () => {
    const a = new FlightAssist();
    a.takeOff();
    a.update(ground, 0.02);
    const actions = a.update(ground, START_TIMEOUT_S + 1);
    expect(a.phase).toBe("idle");
    expect(actions).toEqual({ arm: false });
    expect(a.text(ground)).toBe("The motors would not start. Press T to try again.");
    a.takeOff();
    expect(a.phase).toBe("starting");
    expect(a.text(ground)).toBe("Starting motors...");
  });

  test("Take off does nothing in the air", () => {
    const a = new FlightAssist();
    a.takeOff();
    a.update(airborne(0.1), 0.02);
    a.takeOff();
    expect(a.phase).toBe("climbing");
  });

  test("pushing up or down during the climb hands over to the pilot", () => {
    const a = new FlightAssist();
    a.takeOff();
    a.update(airborne(0.1), 0.02);
    a.update(airborne(1, { manualClimb: -1 }), 0.02);
    expect(a.phase).toBe("hovering");
  });

  test("land: QLAND, then idle once the firmware has disarmed, with the landed message", () => {
    const a = new FlightAssist();
    a.takeOff();
    a.update(airborne(0.1), 0.02);
    a.update(airborne(3), 0.02);
    a.land();
    expect(a.phase).toBe("landing");
    expect(a.text(ground)).toBe("Landing...");
    expect(a.update(airborne(2), 0.02)).toEqual({ modeSwitch: MODE_SWITCH.land });
    expect(a.update(obs({ armed: false, mode: "QLAND", heightM: 0 }), 0.02)).toEqual({
      arm: false,
    });
    expect(a.phase).toBe("idle");
    expect(a.text(ground)).toBe("Landed. Press T to take off again.");
    // The firmware says "not ready" for a while after landing: the pilot still reads "Landed".
    expect(a.text(obs({ readyToArm: false }))).toBe("Landed. Press T to take off again.");
  });

  test("land: the motors are switched off when the firmware has not, after a few seconds down", () => {
    const a = new FlightAssist();
    a.takeOff();
    a.update(airborne(0.1), 0.02);
    a.land();
    const down = obs({ armed: true, mode: "QLAND", heightM: 0.02 });
    expect(a.update(down, LANDED_DISARM_AFTER_S - 0.5)).toEqual({ modeSwitch: MODE_SWITCH.land });
    // A bounce resets the count.
    a.update(obs({ armed: true, mode: "QLAND", heightM: 0.5 }), 0.1);
    expect(a.update(down, LANDED_DISARM_AFTER_S - 0.5).arm).toBeUndefined();
    expect(a.update(down, 1)).toEqual({ arm: false, modeSwitch: MODE_SWITCH.land });
  });

  test("pushing up while landing cancels the landing", () => {
    const a = new FlightAssist();
    a.takeOff();
    a.update(airborne(0.1), 0.02);
    a.land();
    expect(a.update(airborne(2, { manualClimb: 1 }), 0.02)).toEqual({
      modeSwitch: HOVER_MODE_SWITCH,
    });
    expect(a.phase).toBe("hovering");
  });

  test("a firmware that disarms by itself, or a crash, ends the assist", () => {
    const a = new FlightAssist();
    a.takeOff();
    a.update(airborne(0.1), 0.02);
    a.update(airborne(3), 0.02);
    expect(a.update(obs({ armed: false }), 0.02)).toEqual({ arm: false });
    expect(a.phase).toBe("idle");
    a.takeOff();
    a.update(airborne(0.1), 0.02);
    a.update(obs({ flying: false }), 0.02);
    expect(a.phase).toBe("idle");
    expect(a.text(obs({ flying: false }))).toBe("Getting the simulator ready...");
  });

  test("joins a flight already in the air (back from the advanced controls)", () => {
    const a = new FlightAssist();
    a.update(airborne(3), 0.02);
    expect(a.phase).toBe("hovering");
    a.land();
    expect(a.phase).toBe("landing");
  });

  test("reset puts it back to idle", () => {
    const a = new FlightAssist();
    a.takeOff();
    a.reset();
    expect(a.phase).toBe("idle");
  });
});
