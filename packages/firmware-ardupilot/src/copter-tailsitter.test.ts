import type { SimModel, Vec3 } from "@drone-sim/physics";
import { NEUTRAL_PILOT } from "@drone-sim/protocol";
import { describe, expect, test } from "vitest";
import {
  ARDUPILOT_MOTOR_DEFAULTS,
  actuatorToThrust,
  bodyToCopterFrame,
  COPTER_TAILSITTER,
  checkQuadXTailsitter,
  controlAuthority,
  hoverCommand,
  hoverThrottle,
  MODE_SWITCH,
  motorModel,
  rateGains,
  thrustToActuator,
} from "./copter-tailsitter.js";
import { fixedWing } from "./fixed-wing.js";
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

/** MODEL at 2.5 kg: a hover throttle in the middle of ArduPilot's range. */
const HEAVY: SimModel = { ...MODEL, massKg: 2.5 };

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

  test("thrustToActuator inverts it, as Thrust_Linearization::thrust_to_actuator", () => {
    // t = 0.3375: x = (-0.35 + √(0.1225 + 4·0.65·0.3375)) / 1.3 = (-0.35 + 1) / 1.3 = 0.5 → 0.55.
    expect(thrustToActuator(0.3375)).toBeCloseTo(0.55, 12);
    expect(thrustToActuator(0)).toBe(0.15);
    expect(thrustToActuator(1)).toBeCloseTo(0.95, 12);
    for (const a of [0.2, 0.4, 0.7, 0.9])
      expect(thrustToActuator(actuatorToThrust(a))).toBeCloseTo(a, 12);
    // Zero expo is linear.
    const linear = { ...ARDUPILOT_MOTOR_DEFAULTS, thrustExpo: 0 };
    expect(thrustToActuator(0.5, linear)).toBeCloseTo(0.55, 12);
  });

  test("hover command: the rotors carry the weight", () => {
    // 4 rotors · 10 N · c = 1 kg · 9.80665 m/s² → c = 0.24516625.
    expect(hoverCommand(MODEL)).toBeCloseTo(0.24516625, 9);
  });

  test("hover throttle: ArduPilot's thrust fraction at the hover command, to 0.001", () => {
    // Default motor model: x = (0.24516625 - 0.15) / 0.8 = 0.11895781;
    // 0.65·x² + 0.35·x = 0.0508334 → 0.051.
    expect(hoverThrottle(MODEL, ARDUPILOT_MOTOR_DEFAULTS)).toBe(0.051);
    // HEAVY's own motor model (SPIN_MIN 0.123): c = 2.5 · 9.80665 / 40 = 0.61291563,
    // x = (0.61291563 - 0.123) / 0.827 = 0.59240100; 0.65·x² + 0.35·x = 0.4354517 → 0.435.
    expect(hoverThrottle(HEAVY)).toBe(0.435);
  });

  test("an aircraft the rotors cannot lift is rejected", () => {
    expect(() => hoverCommand({ ...MODEL, massKg: 5 })).toThrow("cannot lift");
  });
});

describe("motor model from the thrust curves", () => {
  test("SPIN_MIN: all rotors lift the reference's 0.2003 of the weight", () => {
    // 40 N · c = 0.2003 · 2.5 kg · 9.80665 m/s² = 4.9106799 N → c = 0.12276700 → 0.123.
    expect(motorModel(HEAVY)).toEqual({ ...ARDUPILOT_MOTOR_DEFAULTS, spinMin: 0.123 });
  });

  test("SPIN_ARM follows SPIN_MIN down, never above it", () => {
    // 40 N · c = 0.2003 · 1 kg · 9.80665 m/s² = 1.9642720 N → c = 0.0491068 → 0.049.
    expect(motorModel(MODEL)).toEqual({
      ...ARDUPILOT_MOTOR_DEFAULTS,
      spinMin: 0.049,
      spinArm: 0.049,
    });
  });

  test("a SPIN_MIN above the firmware's 0.3 is rejected", () => {
    // Thrust only starts at 0.35: per rotor 1.9642720 / 4 = 0.491068 N at
    // c = 0.35 + 0.65 · (0.491068 - 0.01) / 9.99 = 0.38130.
    const late = {
      ...MODEL,
      rotors: MODEL.rotors.map((r) => ({
        ...r,
        thrustCurveN: [
          [0, 0],
          [0.35, 0.01],
          [1, 10],
        ] as [number, number][],
      })),
    };
    expect(() => motorModel(late)).toThrow("Q_M_SPIN_MIN would be 0.381");
  });
});

describe("control authority and rate gains", () => {
  test("authority: the mixer's 0.5 per motor through the motor model and the curves", () => {
    // Hover demand t = 0.4354517 (see the hover throttle test). x(t ± 0.02) = 0.6100760 and
    // 0.5743580, so dx/dt = 0.0357180 / 0.04 = 0.892950; da/dt = 0.827 · 0.892950 = 0.738470
    // and dT/dt = 10 N · 0.738470 = 7.38470 N, dQ/dt = 0.0738470 N·m.
    // Roll and pitch: 4 · 0.5 · 0.1 m · 7.38470 N / 0.01 kg·m² = 147.694 rad/s².
    // Yaw: 4 · 0.5 · 0.0738470 N·m / 0.01 kg·m² = 14.7694 rad/s².
    const a = controlAuthority(HEAVY);
    expect(a.roll).toBeCloseTo(147.694, 2);
    expect(a.pitch).toBeCloseTo(147.694, 2);
    expect(a.yaw).toBeCloseTo(14.7694, 3);
  });

  test("authority uses the inertia about each copter axis: roll I_zz, pitch I_yy, yaw I_xx", () => {
    const a = controlAuthority({
      ...HEAVY,
      inertiaBody: [
        [0.02, 0, 0],
        [0, 0.04, 0],
        [0, 0, 0.05],
      ],
    });
    expect(a.roll).toBeCloseTo(147.694 / 5, 2);
    expect(a.pitch).toBeCloseTo(147.694 / 4, 2);
    expect(a.yaw).toBeCloseTo(14.7694 / 2, 3);
  });

  test("rate gains: the defaults times the reference's authority over the aircraft's", () => {
    // Roll, pitch: k = 132.684 / 147.694 = 0.898371; yaw: k = 12.7938 / 14.7694 = 0.866237.
    const g = rateGains(HEAVY);
    expect(g.roll).toEqual({ p: 0.2246, i: 0.2246, d: 0.003234, ff: 0 });
    expect(g.pitch).toEqual({ p: 0.2246, i: 0.2246, d: 0.003234, ff: 0.1797 });
    expect(g.yaw).toEqual({ p: 0.1559, i: 0.1559, d: 0, ff: 0.1732 });
  });
});

describe("COPTER_TAILSITTER profile", () => {
  test("parameters: copter-motor-only tailsitter, quad X, motors on SERVO5..8, switches", () => {
    const p = COPTER_TAILSITTER.params(HEAVY);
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

  test("parameters: motor model, hover throttle and rate gains derived from the model", () => {
    // Values from the motor model, hover throttle and rate gain tests above.
    expect(Object.fromEntries(COPTER_TAILSITTER.params(HEAVY))).toMatchObject({
      Q_M_SPIN_ARM: 0.1,
      Q_M_SPIN_MIN: 0.123,
      Q_M_SPIN_MAX: 0.95,
      Q_M_THST_EXPO: 0.65,
      Q_M_THST_HOVER: 0.435,
      Q_A_RAT_RLL_P: 0.2246,
      Q_A_RAT_RLL_I: 0.2246,
      Q_A_RAT_RLL_D: 0.003234,
      Q_A_RAT_RLL_FF: 0,
      Q_A_RAT_PIT_P: 0.2246,
      Q_A_RAT_PIT_FF: 0.1797,
      Q_A_RAT_YAW_P: 0.1559,
      Q_A_RAT_YAW_I: 0.1559,
      Q_A_RAT_YAW_D: 0,
      Q_A_RAT_YAW_FF: 0.1732,
    });
  });

  test("parameters refuse a hover throttle outside the firmware's 0.125..0.6875", () => {
    // MODEL, 1 kg on 40 N: SPIN_MIN 0.049, x = (0.24516625 - 0.049) / 0.901 = 0.2177206;
    // 0.65·x² + 0.35·x = 0.1070137 → 0.107, below 0.125.
    expect(() => COPTER_TAILSITTER.params(MODEL)).toThrow("Q_M_THST_HOVER would be 0.107");
    // 3.9 kg on 40 N: SPIN_MIN 0.192, hover command 0.95615, above SPIN_MAX: thrust fraction 1.
    expect(() => COPTER_TAILSITTER.params({ ...MODEL, massKg: 3.9 })).toThrow(
      "Q_M_THST_HOVER would be 1",
    );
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

  test("rc: a lost pilot link sends throttle below THR_FS_VALUE, centred sticks, switches kept", () => {
    const rc = COPTER_TAILSITTER.rc({
      roll: 1,
      pitch: -1,
      yaw: 0.5,
      throttle: 0.5,
      buttons: { arm: true, mode: 1 },
      failsafe: true,
    });
    expect(rc).toEqual([1500, 1500, 900, 1500, 1500, 2000]);
    const params = COPTER_TAILSITTER.params(HEAVY);
    expect(params.get("THR_FAILSAFE")).toBe(1);
    expect(rc[2]).toBeLessThan(params.get("THR_FS_VALUE") as number);
    // The throttle stick's lowest PWM (1000) is above the threshold: no failsafe from the stick.
    expect(COPTER_TAILSITTER.rc(NEUTRAL_PILOT)[2]).toBeGreaterThan(
      params.get("THR_FS_VALUE") as number,
    );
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
    expect(MODE_SWITCH.slice(0, 3).map((m) => m.pwmUs)).toEqual([1000, 1500, 2000]);
    const p = Object.fromEntries(COPTER_TAILSITTER.params(HEAVY));
    expect([p.FLTMODE1, p.FLTMODE4, p.FLTMODE6]).toEqual([18, 19, 20]);
    expect(MODE_SWITCH.slice(0, 3).map((m) => m.mode)).toEqual(["QHOVER", "QLOITER", "QLAND"]);
  });

  test("CRUISE (#36) at 1295 µs, FLTMODE2's band 1231..1360: plane flight only with aero tables", () => {
    expect(MODE_SWITCH[3]).toEqual({ mode: "CRUISE", pwmUs: 1295 });
    expect(COPTER_TAILSITTER.rc({ ...NEUTRAL_PILOT, buttons: { arm: false, mode: 3 } })[4]).toBe(
      1295,
    );
    // Without tables FLTMODE2 repeats QHOVER and nothing of plane flight is written.
    const without = Object.fromEntries(COPTER_TAILSITTER.params(HEAVY));
    expect(without.FLTMODE2).toBe(18);
    expect(without).not.toHaveProperty("AIRSPEED_MIN");
    expect(without).not.toHaveProperty("TRIM_THROTTLE");
  });

  test("with aero tables: CRUISE on FLTMODE2 and the fixed-wing parameters of `fixedWing`", () => {
    // C_L = 0.08/° up to 10° (C_L,max 0.8), C_D 0.05, S 0.1 m²; 2.5 kg at standard gravity, ISA
    // sea level: V_s = √(2 · 24.517 / (1.225 · 0.1 · 0.8)) = 22.37 m/s, MIN ⌈26.85⌉ = 27,
    // MAX ⌈40.5⌉ = 41. The rotors are 10 N each with 0.1 m propellers.
    const flat = (f: (a: number) => number): number[][][] =>
      [10, 20].map(() => [-20, 0, 20].map(() => [-90, -10, 0, 10, 20, 90].map(f)));
    const cl = (a: number) =>
      Math.abs(a) <= 10 ? 0.08 * a : Math.abs(a) <= 20 ? Math.sign(a) * 0.6 : 0;
    const withAero: SimModel = {
      ...HEAVY,
      rotors: HEAVY.rotors.map((r) => ({ ...r, propDiameterM: 0.1 })),
      aero: {
        tables: {
          format: "drone-sim/aero-tables",
          version: 1,
          level: "quick",
          solver: "test",
          inputHash: "test",
          reference: { pointBody: [0, 0, 0], areaM2: 0.1, chordM: 0.1, spanM: 0.5 },
          grid: {
            alphaDeg: [-90, -10, 0, 10, 20, 90],
            betaDeg: [-20, 0, 20],
            airspeedMps: [10, 20],
          },
          coefficients: {
            CL: flat(cl),
            CD: flat(() => 0.05),
            CY: flat(() => 0),
            Cl: flat(() => 0),
            Cm: flat(() => 0),
            Cn: flat(() => 0),
          },
        },
        panelAreaM2: 0.1,
        washed: [],
      },
    };
    const p = Object.fromEntries(COPTER_TAILSITTER.params(withAero));
    const motor = motorModel(withAero);
    const fw = fixedWing(withAero, (c) => actuatorToThrust(c, motor), motor.spinMax);
    expect(fw.airspeedMin).toBe(27);
    expect(fw.airspeedMax).toBe(41);
    expect(p).toMatchObject({
      FLTMODE2: 7,
      ARSPD_USE: 1,
      AIRSPEED_MIN: 27,
      AIRSPEED_CRUISE: fw.airspeedCruise,
      AIRSPEED_MAX: 41,
      TRIM_THROTTLE: fw.trimThrottlePct,
      Q_TAILSIT_RAT_FW: 50,
    });
    // TRIM_THROTTLE is the cruise command seen through the motor model, in percent.
    expect(p.TRIM_THROTTLE).toBe(Math.round(100 * actuatorToThrust(fw.cruiseCommand, motor)));
  });
});
