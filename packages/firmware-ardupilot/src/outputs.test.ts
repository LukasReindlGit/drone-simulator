import { describe, expect, test } from "vitest";
import { type OutputMap, pwmToActuators, validateOutputMap } from "./outputs.js";
import { decodeServoPacket } from "./servo-packet.js";
import { recorded } from "./test-helpers.js";

const motor = { kind: "motor", pwmMinUs: 1000, pwmMaxUs: 2000 } as const;
const servo = { kind: "servo", pwmMinUs: 1100, pwmTrimUs: 1500, pwmMaxUs: 1900 } as const;

describe("pwmToActuators", () => {
  test("motor: (pwm - min) / (max - min), clamped to 0..1", () => {
    const map: OutputMap = [{ channel: 1, actuator: "m", ...motor }];
    // Hand calculation: (1500 - 1000) / (2000 - 1000) = 0.5; (1250 - 1000) / 1000 = 0.25.
    expect(pwmToActuators([1500], map)).toEqual({ m: 0.5 });
    expect(pwmToActuators([1250], map)).toEqual({ m: 0.25 });
    expect(pwmToActuators([1000], map)).toEqual({ m: 0 });
    expect(pwmToActuators([2000], map)).toEqual({ m: 1 });
    expect(pwmToActuators([2100], map)).toEqual({ m: 1 });
    expect(pwmToActuators([950], map)).toEqual({ m: 0 });
  });

  test("servo: linear on each side of trim, -1..1", () => {
    const map: OutputMap = [{ channel: 1, actuator: "s", ...servo }];
    // (1700 - 1500) / (1900 - 1500) = 0.5; (1300 - 1500) / (1500 - 1100) = -0.5.
    expect(pwmToActuators([1700], map)).toEqual({ s: 0.5 });
    expect(pwmToActuators([1300], map)).toEqual({ s: -0.5 });
    expect(pwmToActuators([1500], map)).toEqual({ s: 0 });
    expect(pwmToActuators([1900], map)).toEqual({ s: 1 });
    expect(pwmToActuators([1100], map)).toEqual({ s: -1 });
    expect(pwmToActuators([2000], map)).toEqual({ s: 1 });
    expect(pwmToActuators([1000], map)).toEqual({ s: -1 });
  });

  test("PWM 0 or a missing channel means no output: motor stopped, servo at trim", () => {
    const map: OutputMap = [
      { channel: 1, actuator: "m", ...motor },
      { channel: 2, actuator: "s", ...servo },
      { channel: 20, actuator: "far", ...motor },
    ];
    expect(pwmToActuators([0, 0], map)).toEqual({ m: 0, s: 0, far: 0 });
  });

  test("recorded packets: all-zero start-up packet and initialised outputs", () => {
    const map: OutputMap = [
      { channel: 1, actuator: "aileron", ...servo },
      { channel: 5, actuator: "motor1", ...motor },
      { channel: 8, actuator: "motor4", ...motor },
    ];
    const boot = decodeServoPacket(recorded(0));
    const later = decodeServoPacket(recorded(36000));
    expect(pwmToActuators(boot?.pwm ?? [], map)).toEqual({ aileron: 0, motor1: 0, motor4: 0 });
    // SERVO1 1500 µs = trim; SERVO5 and SERVO8 at 1000 µs = motor minimum.
    expect(pwmToActuators(later?.pwm ?? [], map)).toEqual({ aileron: 0, motor1: 0, motor4: 0 });
    expect(later?.pwm[2]).toBe(1100);
  });
});

describe("validateOutputMap", () => {
  test("accepts a sane map", () => {
    expect(() =>
      validateOutputMap([
        { channel: 1, actuator: "a", ...servo },
        { channel: 5, actuator: "b", ...motor },
      ]),
    ).not.toThrow();
  });

  test.each<[string, OutputMap]>([
    ["channel 0", [{ channel: 0, actuator: "a", ...motor }]],
    ["channel 33", [{ channel: 33, actuator: "a", ...motor }]],
    ["fractional channel", [{ channel: 1.5, actuator: "a", ...motor }]],
    [
      "channel twice",
      [
        { channel: 1, actuator: "a", ...motor },
        { channel: 1, actuator: "b", ...motor },
      ],
    ],
    [
      "actuator twice",
      [
        { channel: 1, actuator: "a", ...motor },
        { channel: 2, actuator: "a", ...motor },
      ],
    ],
    ["min = max", [{ channel: 1, actuator: "a", kind: "motor", pwmMinUs: 1500, pwmMaxUs: 1500 }]],
    ["min > max", [{ channel: 1, actuator: "a", kind: "motor", pwmMinUs: 2000, pwmMaxUs: 1000 }]],
    ["trim outside min..max", [{ channel: 1, actuator: "a", ...servo, pwmTrimUs: 1950 }]],
    [
      "NaN limit",
      [{ channel: 1, actuator: "a", kind: "motor", pwmMinUs: Number.NaN, pwmMaxUs: 2000 }],
    ],
  ])("rejects %s", (_name, map) => {
    expect(() => validateOutputMap(map)).toThrow(RangeError);
  });
});
