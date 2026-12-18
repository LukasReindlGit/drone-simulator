// The example aircraft compiles into a SimModel that physics accepts, whose motors sit where
// ArduPilot's quad X tailsitter expects them, and that the firmware profile can fly.
import {
  COPTER_TAILSITTER,
  checkQuadXTailsitter,
  hoverCommand,
  motorModel,
} from "@drone-sim/firmware-ardupilot";
import { checkSimModel, RigidBodyPhysics, rotate, STANDARD_ENVIRONMENT } from "@drone-sim/physics";
import { expect, test } from "vitest";
import { crashReason } from "./crash.js";
import {
  compileExampleAircraft,
  tailsitterRestHeightM,
  tailsitterSpawn,
} from "./example-aircraft.js";
import { XWING_REST_HEIGHT_M, XWING_TAILSITTER } from "./xwing-tailsitter.js";

test("examples/x-wing-tailsitter compiles into a quad X tailsitter SimModel of about 1.1 kg", () => {
  const { model, warnings } = compileExampleAircraft();
  expect(() => checkSimModel(model)).not.toThrow();
  expect(() => checkQuadXTailsitter(model)).not.toThrow();
  // Parts and the hand-entered structure: 0.202 + 0.02 + 4 · 0.0164 + 0.81 = 1.0976 kg;
  // x = (0.202 · -0.12 + 0.02 · -0.15 + 0.0656 · -0.03 + 0.81 · -0.145) / 1.0976
  //   = -0.146658 / 1.0976 = -0.1336170.
  expect(model.massKg).toBeCloseTo(1.0976, 12);
  expect(model.cgBody[0]).toBeCloseTo(-0.133617, 6);
  expect(model.cgBody[1]).toBeCloseTo(0, 12);
  expect(model.cgBody[2]).toBeCloseTo(0, 12);
  // No warning: thrust-to-weight 4 · 8.7282 / (1.0976 · 9.80665) = 3.24, CG on the centreline
  // inside the rotors, the test on the battery's 4 cells and up to full throttle.
  expect(warnings).toEqual([]);
});

test("the example hovers inside the measured thrust table, and the profile accepts it", () => {
  const { model } = compileExampleAircraft();
  // Per rotor 1.0976 · 9.80665 / 4 = 2.690945 N, just below the first published row (0.5,
  // 2.7569 N), on the line from (0, 0): c = 0.5 · 2.690945 / 2.7569 = 0.488038.
  expect(hoverCommand(model)).toBeCloseTo(0.488038, 5);
  // SPIN_MIN: 0.2003 of the weight, on the same line: 0.2003 · 0.488038 = 0.097754 → 0.098.
  expect(motorModel(model).spinMin).toBe(0.098);
  expect(() => COPTER_TAILSITTER.params(model)).not.toThrow();
});

test("rest height: the CG above the lowest gear contact", () => {
  expect(tailsitterRestHeightM(XWING_TAILSITTER)).toBeCloseTo(XWING_REST_HEIGHT_M, 12);
  // Example: trailing edge at -(0.08 + 0.16) = -0.24 m, CG at -0.133617 m.
  expect(tailsitterRestHeightM(compileExampleAircraft().model)).toBeCloseTo(0.106383, 6);
});

test("the example stands upright on its gear at the spawn point with the motors off", () => {
  const { model } = compileExampleAircraft();
  const physics = new RigidBodyPhysics(model);
  let t = physics.reset(tailsitterSpawn(model), STANDARD_ENVIRONMENT);
  for (let i = 0; i < 2 * 1200; i++) {
    t = physics.step(1 / 1200, {}, STANDARD_ENVIRONMENT);
    expect(crashReason(model, t)).toBeUndefined();
  }
  // Four springs carry the weight: 1.0976 · 9.80665 / 4 / 2000 N/m = 1.345 mm of compression.
  expect(t.positionNed[2]).toBeCloseTo(-tailsitterRestHeightM(model) + 0.001345, 5);
  expect(rotate(t.attitudeNedFrd, [1, 0, 0])[2]).toBeCloseTo(-1, 9);
  expect(Math.hypot(...t.velocityNed)).toBeLessThan(1e-6);
});
