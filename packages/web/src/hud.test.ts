import type { SessionMessage, StateMessage } from "@drone-sim/protocol";
import { describe, expect, test } from "vitest";
import { aeroText, hint, hudText } from "./hud.js";

const state: StateMessage = {
  v: 1,
  type: "state",
  t: 12.34,
  pos_ned: [0, 0, -3],
  q_ned_frd: [1, 0, 0, 0],
  motors: [],
  rtf: 0.987,
  vel_ned: [3, -4, -1.26],
};
const session: SessionMessage = {
  v: 1,
  type: "session",
  state: "flying",
  armed: true,
  mode: "QHOVER",
};

describe("hudText", () => {
  test("shows altitude, speed, climb, session state, mode, armed, real-time factor and time", () => {
    expect(hudText(true, session, state, 2.96)).toEqual({
      connection: "connected",
      session: "flying",
      mode: "QHOVER",
      armed: "armed",
      rtf: "0.99×",
      time: "12.3 s",
      altitude: "3.0 m",
      // Hand calculation: hypot(3, −4) = 5; climbing at 1.26 m/s (NED down −1.26).
      speed: "5.0 m/s",
      climb: "+1.3 m/s",
      aero: "–",
      hint: "W/S throttle (it stays where you leave it), Space holds height, 3 lands gently.",
    });
  });

  test("says unknown instead of guessing before anything arrived", () => {
    expect(hudText(false, undefined, undefined)).toEqual({
      connection: "disconnected",
      session: "unknown",
      mode: "unknown",
      armed: "unknown",
      rtf: "–",
      time: "–",
      altitude: "–",
      speed: "–",
      climb: "–",
      aero: "–",
      hint: "Connecting to the simulator…",
    });
  });

  test("says which aero bake the flight uses, and whether it is stale or missing (#15)", () => {
    const quick = { level: "quick", stale: false } as const;
    expect(hudText(true, session, state, 1, quick).aero).toBe("quick bake");
    expect(aeroText({ level: "quick", stale: true, solver: "s" })).toBe("quick bake, stale");
    expect(aeroText({ level: "full", stale: false })).toBe("full bake");
    expect(aeroText({ level: "none", stale: false })).toBe("none (not baked)");
    expect(aeroText(undefined)).toBe("–");
  });

  test("shows a failure's reason and a disarmed aircraft; no rtf before it is measured", () => {
    const failed = {
      ...session,
      state: "failed",
      detail: "SITL exited",
      armed: false,
      mode: null,
    } as const;
    expect(hudText(true, failed, { ...state, rtf: null })).toMatchObject({
      session: "failed: SITL exited",
      armed: "disarmed",
      mode: "unknown",
      rtf: "–",
    });
  });

  test("a descent has a minus sign; a tiny climb shows none", () => {
    expect(hudText(true, session, { ...state, vel_ned: [0, 0, 0.5] }).climb).toBe("−0.5 m/s");
    expect(hudText(true, session, { ...state, vel_ned: [0, 0, 0.01] }).climb).toBe("0.0 m/s");
  });
});

describe("hint", () => {
  test("walks the pilot through a first flight", () => {
    const flying = { ...session, armed: false };
    expect(hint(true, { ...flying, ready_to_arm: null })).toMatch(/getting ready/);
    expect(hint(true, { ...flying, ready_to_arm: false })).toMatch(/getting ready/);
    expect(hint(true, { ...flying, ready_to_arm: true })).toMatch(/Press Enter to arm/);
    expect(hint(true, session)).toMatch(/holds height/);
  });

  test("a crash says why and how to start over", () => {
    expect(
      hint(true, { ...session, state: "crashed", detail: "gear hit the ground at 4.0 m/s" }),
    ).toBe("Crashed: gear hit the ground at 4.0 m/s. Press R to reset.");
    expect(hint(true, { ...session, state: "failed", detail: "x" })).toMatch(/Press R to restart/);
    expect(hint(true, { ...session, state: "idle" })).toMatch(/Press R/);
    expect(hint(true, { ...session, state: "starting" })).toMatch(/Starting/);
  });
});
