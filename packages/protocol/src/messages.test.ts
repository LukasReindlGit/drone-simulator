import { describe, expect, test } from "vitest";
import {
  encodeMessage,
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
  motors: [{ id: "motor_1", pos: [-0.05, 0.05, 0.1], axis: [1, 0, 0], spin: -1 }],
};

describe("protocol v1", () => {
  test("the version is 1", () => {
    expect(PROTOCOL_VERSION).toBe(1);
  });

  test.each([STATE, PILOT, SESSION, AIRCRAFT])("a $type message survives encode and parse", (m) => {
    expect(parseMessage(encodeMessage(m))).toEqual(m);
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
    [
      "a bad spin",
      JSON.stringify({
        ...AIRCRAFT,
        motors: [{ id: "m", pos: [0, 0, 0], axis: [1, 0, 0], spin: 2 }],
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
