import { describe, expect, test } from "vitest";
import {
  encodeMessage,
  type FlapShape,
  type Message,
  PROTOCOL_VERSION,
  ProtocolError,
  parseMessage,
} from "./index.js";

const STATE: Message = {
  v: 1,
  type: "state",
  t: 12.3025,
  pos_ned: [0.1, -0.2, -3.05],
  q_ned_frd: [0.7, 0, 0.7, 0],
  motors: [0.52, 0.55, 0.51, 0.54],
  rtf: 0.99,
};

const PILOT: Message = {
  v: 1,
  type: "pilot",
  seq: 812,
  roll: 0,
  pitch: -0.1,
  yaw: 0,
  throttle: 0.48,
  buttons: { arm: true, mode: 1 },
};

const SESSION: Message = {
  v: 1,
  type: "session",
  state: "flying",
  armed: true,
  mode: "QHOVER",
};

const AIRCRAFT: Message = {
  v: 1,
  type: "aircraft",
  name: "X-wing",
  cg: [-0.1, 0, 0],
  wings: [
    {
      id: "wing_1",
      root_le: [0, 0, 0],
      root_te: [-0.2, 0, 0],
      tip_le: [-0.1, 0.1, 0.2],
      tip_te: [-0.2, 0.1, 0.2],
    },
  ],
  motors: [
    { id: "motor_1", pos: [-0.05, 0.05, 0.1], axis: [1, 0, 0], spin: -1, prop_diameter: 0.1016 },
  ],
};

describe("protocol v1", () => {
  test("the version is 1", () => {
    expect(PROTOCOL_VERSION).toBe(1);
  });

  test.each([STATE, PILOT, SESSION, AIRCRAFT])("a $type message survives encode and parse", (m) => {
    expect(parseMessage(encodeMessage(m))).toEqual(m);
  });

  test("the fields of #22 survive encode and parse: velocity, readiness, status text, reset", () => {
    const state = { ...STATE, vel_ned: [1.5, -0.5, 0.25] } as Message;
    expect(parseMessage(encodeMessage(state))).toEqual(state);
    const session = { ...SESSION, ready_to_arm: true, text: "PreArm: Throttle too high" };
    expect(parseMessage(encodeMessage(session as Message))).toEqual(session);
    const unknown = { ...SESSION, ready_to_arm: null };
    expect(parseMessage(encodeMessage(unknown as Message))).toEqual(unknown);
    const reset: Message = { v: 1, type: "reset" };
    expect(parseMessage(encodeMessage(reset))).toEqual(reset);
  });

  test("the flaps' commands and angles (#35) survive encode and parse", () => {
    const state = { ...STATE, flap_commands: [0.5, -1, 0, 0.25], flap_angles: [0.2, -0.4, 0, 0.1] };
    expect(parseMessage(encodeMessage(state as Message))).toEqual(state);
  });

  test("an aircraft's fuselage and flaps (#34) survive encode and parse; both are optional", () => {
    const flap: FlapShape = {
      id: "flap_1",
      wing: "wing_1",
      root_le: [-0.1, 0, 0],
      root_te: [-0.2, 0, 0],
      tip_le: [-0.15, 0.1, 0.2],
      tip_te: [-0.2, 0.1, 0.2],
    };
    const full = {
      ...AIRCRAFT,
      fuselage: { nose: [0, 0, 0], tail: [-0.45, 0, 0], diameter: 0.12 },
      flaps: [flap],
    } as Message;
    expect(parseMessage(encodeMessage(full))).toEqual(full);
    const parsed = parseMessage(encodeMessage(AIRCRAFT));
    expect(parsed).not.toHaveProperty("fuselage");
    expect(parsed).not.toHaveProperty("flaps");
  });

  test("the aero bake in use (#15) survives encode and parse; it is optional", () => {
    const quick = {
      ...AIRCRAFT,
      aero: { level: "quick", stale: true, solver: "quick:xfoil6.99+avl3.52:strips-2" },
    } as Message;
    expect(parseMessage(encodeMessage(quick))).toEqual(quick);
    const none = { ...AIRCRAFT, aero: { level: "none", stale: false } } as Message;
    expect(parseMessage(encodeMessage(none))).toEqual(none);
    expect(parseMessage(encodeMessage(AIRCRAFT))).not.toHaveProperty("aero");
  });

  test("the architecture's example state message parses", () => {
    const text =
      '{ "v": 1, "type": "state", "t": 12.3025, "pos_ned": [0.1, -0.2, -3.05], "q_ned_frd": [0.7, 0, 0.7, 0], "motors": [0.52, 0.55, 0.51, 0.54], "rtf": 0.99 }';
    expect(parseMessage(text)).toEqual(STATE);
  });

  test("the architecture's example pilot message parses", () => {
    const text =
      '{ "v": 1, "type": "pilot", "seq": 812, "roll": 0.0, "pitch": -0.1, "yaw": 0.0, "throttle": 0.48, "buttons": { "arm": true, "mode": 1 } }';
    expect(parseMessage(text)).toEqual(PILOT);
  });

  test("rtf may be null before it is measured, and a session may carry a detail", () => {
    expect(parseMessage(encodeMessage({ ...STATE, rtf: null } as Message))).toMatchObject({
      rtf: null,
    });
    const failed = { ...SESSION, state: "failed", detail: "SITL exited", armed: null, mode: null };
    expect(parseMessage(encodeMessage(failed as Message))).toEqual(failed);
  });

  test.each([
    ["not JSON", "{nope"],
    ["not an object", "[1]"],
    ["a wrong version", JSON.stringify({ ...STATE, v: 2 })],
    ["no version", JSON.stringify({ type: "state" })],
    ["an unknown type", JSON.stringify({ v: 1, type: "dance" })],
    ["a short position", JSON.stringify({ ...STATE, pos_ned: [1, 2] })],
    ["a string in the attitude", JSON.stringify({ ...STATE, q_ned_frd: [1, 0, 0, "0"] })],
    ["a pilot without buttons", JSON.stringify({ ...PILOT, buttons: undefined })],
    ["a fractional mode", JSON.stringify({ ...PILOT, buttons: { arm: true, mode: 0.5 } })],
    ["an unknown session state", JSON.stringify({ ...SESSION, state: "sleeping" })],
    ["a short velocity", JSON.stringify({ ...STATE, vel_ned: [1, 2] })],
    ["flap angles that are not a list", JSON.stringify({ ...STATE, flap_angles: 0.2 })],
    ["a string flap command", JSON.stringify({ ...STATE, flap_commands: ["up"] })],
    ["a readiness that is not a boolean", JSON.stringify({ ...SESSION, ready_to_arm: "yes" })],
    ["a status text that is not a string", JSON.stringify({ ...SESSION, text: 3 })],
    [
      "a bad spin",
      JSON.stringify({
        ...AIRCRAFT,
        motors: [{ id: "m", pos: [0, 0, 0], axis: [1, 0, 0], spin: 2 }],
      }),
    ],
    [
      "a zero propeller diameter",
      JSON.stringify({
        ...AIRCRAFT,
        motors: [{ id: "m", pos: [0, 0, 0], axis: [1, 0, 0], spin: 1, prop_diameter: 0 }],
      }),
    ],
    [
      "a fuselage without a diameter",
      JSON.stringify({ ...AIRCRAFT, fuselage: { nose: [0, 0, 0], tail: [-1, 0, 0] } }),
    ],
    [
      "a fuselage of zero diameter",
      JSON.stringify({ ...AIRCRAFT, fuselage: { nose: [0, 0, 0], tail: [-1, 0, 0], diameter: 0 } }),
    ],
    ["flaps that are not a list", JSON.stringify({ ...AIRCRAFT, flaps: {} })],
    [
      "an unknown bake level",
      JSON.stringify({ ...AIRCRAFT, aero: { level: "cfd", stale: false } }),
    ],
    ["a bake without stale", JSON.stringify({ ...AIRCRAFT, aero: { level: "quick" } })],
    [
      "a flap without its wing",
      JSON.stringify({
        ...AIRCRAFT,
        flaps: [
          { id: "f", root_le: [0, 0, 0], root_te: [0, 0, 0], tip_le: [0, 0, 0], tip_te: [0, 0, 0] },
        ],
      }),
    ],
  ])("rejects %s", (_, text) => {
    expect(() => parseMessage(text)).toThrow(ProtocolError);
  });

  test("names the field that is wrong", () => {
    expect(() => parseMessage(JSON.stringify({ ...STATE, pos_ned: [1, 2] }))).toThrow(
      /pos_ned: expected 3 numbers/,
    );
  });

  test("refuses to encode a non-finite number instead of sending null", () => {
    expect(() => encodeMessage({ ...STATE, t: Number.NaN } as Message)).toThrow(/t: non-finite/);
  });
});
