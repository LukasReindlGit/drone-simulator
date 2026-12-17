import type { SimModel, Vec3 } from "@drone-sim/physics";
import { NEUTRAL_PILOT } from "@drone-sim/protocol";
import { describe, expect, test } from "vitest";
import {
  actuatorToThrust,
  bodyToCopterFrame,
  COPTER_TAILSITTER,
  checkQuadXTailsitter,
  hoverCommand,
  hoverThrottle,
  MODE_SWITCH,
} from "./copter-tailsitter.js";
import { validateOutputMap } from "./outputs.js";
import { formatParamFile } from "./params.js";

type Rotor = SimModel["rotors"][number];

/** Linear thrust, 10 N at full command, for easy hand calculation. */
function rotor(actuatorId: string, positionBody: Vec3, spin: 1 | -1): Rotor {
  return {
    actuatorId,
    positionBody,
    thrustAxisBody: [1, 0, 0],
    spin,
    thrustCurveN: [
      [0, 0],
      [1, 10],
    ],
    torqueCurveNm: [
      [0, 0],
      [1, 0.1],
    ],
    currentCurveA: [
      [0, 0],
      [1, 10],
    ],
  };
}

/**
 * A 1 kg quad X tailsitter, CG at the datum. Copter front = body +z, copter right = body +y:
 * motor1 front right CCW, motor2 back left CCW, motor3 front left CW, motor4 back right CW.
 */
const MODEL: SimModel = {
  massKg: 1,
  cgBody: [0, 0, 0],
  inertiaBody: [
    [0.01, 0, 0],
    [0, 0.01, 0],
    [0, 0, 0.01],
  ],
  rotors: [
    rotor("motor1", [0, 0.1, 0.1], 1),
    rotor("motor2", [0, -0.1, -0.1], 1),
    rotor("motor3", [0, -0.1, 0.1], -1),
    rotor("motor4", [0, 0.1, -0.1], -1),
  ],
  contacts: [],
  battery: {
    capacityAh: 1,
    openCircuitVoltageV: [
      [0, 14],
      [1, 16],
    ],
    internalResistanceOhm: 0.01,
  },
};

const withRotor = (i: number, change: Partial<Rotor>): SimModel => ({
  ...MODEL,
  rotors: MODEL.rotors.map((r, j) => (j === i ? { ...r, ...change } : r)),
});

describe("tailsitter copter frame", () => {
  test("copter x = body z, copter y = body y, copter z = -body x", () => {
    expect(bodyToCopterFrame([1, 2, 3])).toEqual([3, 2, -1]);
  });

  test("accepts ArduPilot's quad X order and spin directions", () => {
    expect(() => checkQuadXTailsitter(MODEL)).not.toThrow();
  });

  test("rejects a rotor in the wrong quadrant, spinning the wrong way or thrusting sideways", () => {
    expect(() => checkQuadXTailsitter(withRotor(0, { positionBody: [0, -0.1, 0.1] }))).toThrow(
      "motor1: must be front right",
    );
    expect(() => checkQuadXTailsitter(withRotor(1, { positionBody: [0, -0.1, 0.1] }))).toThrow(
      "motor2: must be back left",
    );
    expect(() => checkQuadXTailsitter(withRotor(2, { spin: 1 }))).toThrow(
      "motor3: must spin clockwise",
    );
    expect(() => checkQuadXTailsitter(withRotor(3, { thrustAxisBody: [0, 0, -1] }))).toThrow(
      "motor4: thrust axis must be body +x",
    );
    expect(() => checkQuadXTailsitter(withRotor(3, { actuatorId: "motor5" }))).toThrow(
      "no rotor drives motor4",
    );
    expect(() => checkQuadXTailsitter({ ...MODEL, rotors: MODEL.rotors.slice(0, 3) })).toThrow(
      "expected 4 rotors",
    );
  });

  test("quadrants are taken about the CG, not the datum", () => {
    // CG moved 0.2 m towards the belly: every motor is now behind it in the copter frame.
    expect(() => checkQuadXTailsitter({ ...MODEL, cgBody: [0, 0, 0.2] })).toThrow(
      "motor1: must be front right",
    );
  });
});

describe("motor model and hover throttle", () => {
  test("actuatorToThrust follows Thrust_Linearization with the default spin range and expo", () => {
    // Hand calculation: a = 0.55 → x = (0.55 - 0.15) / 0.8 = 0.5 → 0.65·0.25 + 0.35·0.5 = 0.3375.
    expect(actuatorToThrust(0.55)).toBeCloseTo(0.3375, 12);
    expect(actuatorToThrust(0.15)).toBe(0);
    expect(actuatorToThrust(0.95)).toBeCloseTo(1, 12);
    expect(actuatorToThrust(0.05)).toBe(0);
    expect(actuatorToThrust(1)).toBe(1);
  });

  test("hover command: the rotors carry the weight", () => {
    // 4 rotors · 10 N · c = 1 kg · 9.80665 m/s² → c = 0.24516625.
    expect(hoverCommand(MODEL)).toBeCloseTo(0.24516625, 9);
  });

  test("hover throttle: ArduPilot's thrust fraction at the hover command, to 0.001", () => {
    // x = (0.24516625 - 0.15) / 0.8 = 0.11895781; 0.65·x² + 0.35·x = 0.0508334 → 0.051.
    expect(hoverThrottle(MODEL)).toBe(0.051);
  });

  test("an aircraft the rotors cannot lift is rejected", () => {
    expect(() => hoverCommand({ ...MODEL, massKg: 5 })).toThrow("cannot lift");
  });
});

describe("COPTER_TAILSITTER profile", () => {
  test("parameters: copter-motor-only tailsitter, quad X, motors on SERVO5..8, switches", () => {
    const p = COPTER_TAILSITTER.params(MODEL);
    expect(Object.fromEntries(p)).toMatchObject({
      Q_ENABLE: 1,
      Q_FRAME_CLASS: 1,
      Q_FRAME_TYPE: 1,
      Q_TAILSIT_ENABLE: 2,
      Q_TAILSIT_MOTMX: 15,
      SERVO1_FUNCTION: 0,
      SERVO4_FUNCTION: 0,
      SERVO5_FUNCTION: 33,
      SERVO6_FUNCTION: 34,
      SERVO7_FUNCTION: 35,
      SERVO8_FUNCTION: 36,
      Q_M_THST_HOVER: 0.051,
      FLTMODE_CH: 5,
      FLTMODE1: 18,
      FLTMODE4: 19,
      FLTMODE6: 20,
      INITIAL_MODE: 18,
      RC6_OPTION: 153,
      ARMING_RUDDER: 0,
    });
    // Every name is one ArduPilot accepts, every value finite.
    expect(() => formatParamFile(p)).not.toThrow();
  });

  test("parameters and outputs refuse a model with the wrong motor layout", () => {
    const bad = withRotor(2, { spin: 1 });
    expect(() => COPTER_TAILSITTER.params(bad)).toThrow();
    expect(() => COPTER_TAILSITTER.outputs(bad)).toThrow();
  });

  test("outputs: SERVO5..8 drive motor1..4 over 1000..2000 µs", () => {
    const map = COPTER_TAILSITTER.outputs(MODEL);
    expect(map).toEqual(
      [5, 6, 7, 8].map((channel, i) => ({
        channel,
        actuator: `motor${i + 1}`,
        kind: "motor",
        pwmMinUs: 1000,
        pwmMaxUs: 2000,
      })),
    );
    expect(() => validateOutputMap(map)).not.toThrow();
  });

  test("rc: roll, pitch, throttle, yaw, mode switch, arm switch in µs", () => {
    expect(COPTER_TAILSITTER.rc(NEUTRAL_PILOT)).toEqual([1500, 1500, 1000, 1500, 1000, 1000]);
    expect(
      COPTER_TAILSITTER.rc({
        roll: 1,
        pitch: -1,
        yaw: -0.5,
        throttle: 0.5,
        buttons: { arm: true, mode: 1 },
      }),
    ).toEqual([2000, 1000, 1500, 1250, 1500, 2000]);
  });

  test("rc: sticks and mode clamped to the radio's range", () => {
    const rc = COPTER_TAILSITTER.rc({
      roll: 1.2,
      pitch: -3,
      yaw: 0,
      throttle: 1.5,
      buttons: { arm: false, mode: 7 },
    });
    expect(rc).toEqual([2000, 1000, 2000, 1500, 2000, 1000]);
    expect(COPTER_TAILSITTER.rc({ ...NEUTRAL_PILOT, buttons: { arm: false, mode: -1 } })[4]).toBe(
      1000,
    );
  });

  test("mode switch positions select FLTMODE1, 4 and 6 (ArduPilot's six PWM bands)", () => {
    // read_6pos_switch bands: <1231 → 1, 1491..1620 → 4, ≥1750 → 6.
    expect(MODE_SWITCH.map((m) => m.pwmUs)).toEqual([1000, 1500, 2000]);
    const p = Object.fromEntries(COPTER_TAILSITTER.params(MODEL));
    expect([p.FLTMODE1, p.FLTMODE4, p.FLTMODE6]).toEqual([18, 19, 20]);
    expect(MODE_SWITCH.map((m) => m.mode)).toEqual(["QHOVER", "QLOITER", "QLAND"]);
  });
});
