import {
  ARDUPILOT_MOTOR_DEFAULTS,
  checkQuadXTailsitter,
  controlAuthority,
  DEFAULT_RATE_GAINS,
  hoverCommand,
  hoverThrottle,
  motorModel,
  REFERENCE_AIRFRAME,
  rateGains,
} from "@drone-sim/firmware-ardupilot";
import {
  checkSimModel,
  interpolate,
  RigidBodyPhysics,
  rotate,
  STANDARD_ENVIRONMENT,
} from "@drone-sim/physics";
import { describe, expect, test } from "vitest";
import { crashReason } from "./crash.js";
import { XWING_REST_HEIGHT_M, XWING_SPAWN, XWING_TAILSITTER } from "./xwing-tailsitter.js";

const rotor = XWING_TAILSITTER.rotors[0];
if (rotor === undefined) throw new Error("no rotor");

describe("XWING_TAILSITTER", () => {
  test("is a valid SimModel with ArduPilot's quad X tailsitter motor layout", () => {
    expect(() => checkSimModel(XWING_TAILSITTER)).not.toThrow();
    expect(() => checkQuadXTailsitter(XWING_TAILSITTER)).not.toThrow();
  });

  test("thrust, torque and current curves match their formulas", () => {
    // T(0.5) = 5 N · (0.35 · 0.5 + 0.65 · 0.25) = 1.6875 N; T(1) = 5 N.
    expect(interpolate(rotor.thrustCurveN, 0.5)).toBeCloseTo(1.6875, 12);
    expect(interpolate(rotor.thrustCurveN, 1)).toBeCloseTo(5, 12);
    // Q(1) = 0.016 m · 5 N = 0.08 N·m.
    expect(interpolate(rotor.torqueCurveNm, 1)).toBeCloseTo(0.08, 12);
    // I(1) = 5^1.5 / sqrt(2 · 1.225 · π · 0.0635²) / 0.45 / 14.8 = 11.1803 / 0.17617 / 6.66 = 9.529 A.
    expect(interpolate(rotor.currentCurveA, 1)).toBeCloseTo(9.529, 2);
  });

  test("hovers at about half command; ArduPilot's hover throttle 0.284", () => {
    // Per rotor 0.7 · 9.80665 / 4 = 1.71616 N, between the samples at 0.5 (1.6875 N) and
    // 0.6 (2.22 N): c = 0.5 + 0.1 · (1.71616 - 1.6875) / (2.22 - 1.6875) = 0.505383.
    expect(hoverCommand(XWING_TAILSITTER)).toBeCloseTo(0.505383, 5);
    // x = (0.505383 - 0.15) / 0.8 = 0.444229; 0.65 · x² + 0.35 · x = 0.283746 → 0.284.
    expect(hoverThrottle(XWING_TAILSITTER)).toBe(0.284);
  });

  test("is the firmware profile's reference airframe: it gets exactly the firmware's defaults", () => {
    // Thrust floor: 4 · T(0.15) / (m·g), T(0.15) halfway between the samples at 0.1 (0.2075 N)
    // and 0.2 (0.48 N) = 0.34375 N; 1.375 / 6.864655 = 0.200301.
    const floor = (4 * interpolate(rotor.thrustCurveN, 0.15)) / (XWING_TAILSITTER.massKg * 9.80665);
    expect(floor).toBeCloseTo(0.200301, 6);
    expect(REFERENCE_AIRFRAME.thrustFloorRatio).toBeCloseTo(floor, 4);
    expect(motorModel(XWING_TAILSITTER)).toEqual(ARDUPILOT_MOTOR_DEFAULTS);
    const authority = controlAuthority(XWING_TAILSITTER);
    for (const axis of ["roll", "pitch", "yaw"] as const) {
      expect(REFERENCE_AIRFRAME.authority[axis] / authority[axis], axis).toBeCloseTo(1, 4);
    }
    expect(rateGains(XWING_TAILSITTER)).toEqual(DEFAULT_RATE_GAINS);
  });

  test("stands upright on its gear at the spawn point and stays there with the motors off", () => {
    const physics = new RigidBodyPhysics(XWING_TAILSITTER);
    let t = physics.reset(XWING_SPAWN, STANDARD_ENVIRONMENT);
    expect(rotate(t.attitudeNedFrd, [1, 0, 0])[2]).toBeCloseTo(-1, 12);
    for (let i = 0; i < 2 * 1200; i++) {
      t = physics.step(1 / 1200, {}, STANDARD_ENVIRONMENT);
      expect(crashReason(XWING_TAILSITTER, t)).toBeUndefined();
    }
    // Four springs carry the weight: 0.7 · 9.80665 / 4 / 2000 N/m = 0.858 mm of compression.
    expect(t.positionNed[2]).toBeCloseTo(-XWING_REST_HEIGHT_M + 0.000858, 5);
    expect(rotate(t.attitudeNedFrd, [1, 0, 0])[2]).toBeCloseTo(-1, 9);
    expect(Math.hypot(...t.velocityNed)).toBeLessThan(1e-6);
  });
});
