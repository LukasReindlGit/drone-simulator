import type { SessionMessage, StateMessage } from "@drone-sim/protocol";
import { describe, expect, test } from "vitest";
import { hudText } from "./hud.js";

const state: StateMessage = {
  v: 1,
  type: "state",
  t: 12.34,
  pos_ned: [0, 0, -3],
  q_ned_frd: [1, 0, 0, 0],
  motors: [],
  rtf: 0.987,
};
const session: SessionMessage = {
  v: 1,
  type: "session",
  state: "flying",
  armed: true,
  mode: "QHOVER",
};

describe("hudText", () => {
  test("shows session state, mode, armed, real-time factor and time", () => {
    expect(hudText(true, session, state)).toEqual({
      connection: "connected",
      session: "flying",
      mode: "QHOVER",
      armed: "armed",
      rtf: "0.99×",
      time: "12.3 s",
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
    });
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
});
