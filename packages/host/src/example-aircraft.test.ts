// The example aircraft compiles into a SimModel that physics accepts, whose motors sit where
// ArduPilot's quad X tailsitter expects them, and that the firmware profile can fly.
import {
  COPTER_TAILSITTER,
  checkQuadXTailsitter,
  hoverCommand,
  motorModel,
} from "@drone-sim/firmware-ardupilot";
import {
  checkSimModel,
  quatFromAxisAngle,
  RigidBodyPhysics,
  rotate,
  STANDARD_ENVIRONMENT,
} from "@drone-sim/physics";
import { describe, expect, test } from "vitest";
import { crashReason, detectCrash } from "./crash.js";
import {
  compileBakedExample,
  compileExampleAircraft,
  findExampleAeroBake,
  loadExampleAircraft,
  tailsitterRestHeightM,
  tailsitterSpawn,
} from "./example-aircraft.js";
import { XWING_REST_HEIGHT_M, XWING_TAILSITTER } from "./xwing-tailsitter.js";

describe("examples/x-tail-tailsitter (the default example)", () => {
  test("is the long-body double-X tailsitter", () => {
    const { aircraft, skeleton } = loadExampleAircraft();
    expect(aircraft.name).toBe("x-tail-tailsitter");
    expect(aircraft.skeleton.template).toBe("x-tail-tailsitter");
    // Four main X panels and four tail arms, a flap on each arm, a 0.45 m by 0.12 m body.
    expect(skeleton.wings).toHaveLength(8);
    expect(skeleton.flaps).toHaveLength(4);
    expect(skeleton.fuselage?.tailBody).toEqual([-0.45, 0, 0]);
    expect(skeleton.fuselage?.diameterM).toBe(0.12);
  });

  test("compiles into a quad X tailsitter SimModel of about 1 kg, CG inside the motors", () => {
    const { model, warnings } = compileExampleAircraft();
    expect(() => checkSimModel(model)).not.toThrow();
    expect(() => checkQuadXTailsitter(model)).not.toThrow();
    // Parts and the hand-entered structure: 0.202 + 0.02 + 4 · 0.0164 + 4 · 0.005 + 0.71
    // = 1.0176 kg; the motors at the tail tips' leading edge, x = -0.45 + 0.06 = -0.39, the flap
    // servos (#35) on the hinge line, x = -0.45 + 0.35 · 0.06 = -0.429:
    // battery and flight controller in the front of the fuselage since #36:
    // x = (0.202 · -0.065 + 0.02 · -0.12 + 0.0656 · -0.39 + 0.02 · -0.429 + 0.71 · -0.245) / 1.0176
    //   = -0.223644 / 1.0176 = -0.2197759.
    expect(model.massKg).toBeCloseTo(1.0176, 12);
    expect(model.cgBody[0]).toBeCloseTo(-0.2197759, 6);
    expect(model.cgBody[1]).toBeCloseTo(0, 12);
    expect(model.cgBody[2]).toBeCloseTo(0, 12);
    // Four flaps, each with its servo.
    expect(model.flaps?.map((f) => f.actuatorId)).toEqual(["flap1", "flap2", "flap3", "flap4"]);
    // No warning: thrust-to-weight 4 · 8.7282 / (1.0176 · 9.80665) = 3.50, CG on the centreline
    // inside the rotors, the test on the battery's 4 cells and up to full throttle.
    expect(warnings).toEqual([]);
  });

  test.skipIf(findExampleAeroBake().status !== "current")(
    "with its aero bake: the CG is behind the neutral point, and the compiler says so (#36)",
    () => {
      const { warnings } = compileBakedExample();
      expect(warnings.map((w) => w.code)).toEqual(["cg-behind-neutral-point"]);
      // The quick bake's neutral point at 20 m/s is near x = -0.205 (docs/08): the CG at -0.220 is
      // about 1.5 cm behind it.
      expect(warnings[0]?.message).toMatch(/the CG \(x -0\.220 m\) is 1\.\d cm behind/);
    },
  );

  test("hovers inside the measured thrust table, and the profile accepts it", () => {
    const { model } = compileExampleAircraft();
    // Per rotor 1.0176 · 9.80665 / 4 = 2.494812 N, below the first published row (0.5,
    // 2.7569 N), on the line from (0, 0): c = 0.5 · 2.494812 / 2.7569 = 0.452467.
    expect(hoverCommand(model)).toBeCloseTo(0.452467, 5);
    // SPIN_MIN: 0.2003 of the weight, on the same line: 0.2003 · 0.452467 = 0.090629 → 0.091.
    expect(motorModel(model).spinMin).toBe(0.091);
    expect(() => COPTER_TAILSITTER.params(model)).not.toThrow();
  });

  test("rest height: the CG above the tail tips", () => {
    // Tail tips' trailing edges at -0.45 m, CG at -0.2197759 m.
    expect(tailsitterRestHeightM(compileExampleAircraft().model)).toBeCloseTo(0.2302241, 6);
  });

  test("stands upright on its tail tips at the spawn point with the motors off", () => {
    const { model } = compileExampleAircraft();
    const physics = new RigidBodyPhysics(model);
    let t = physics.reset(tailsitterSpawn(model), STANDARD_ENVIRONMENT);
    for (let i = 0; i < 2 * 1200; i++) {
      t = physics.step(1 / 1200, {}, STANDARD_ENVIRONMENT);
      expect(crashReason(model, t)).toBeUndefined();
    }
    // Four springs carry the weight: 1.0176 · 9.80665 / 4 / 2000 N/m = 1.247 mm of compression.
    expect(t.positionNed[2]).toBeCloseTo(-tailsitterRestHeightM(model) + 0.001247, 5);
    expect(rotate(t.attitudeNedFrd, [1, 0, 0])[2]).toBeCloseTo(-1, 9);
    expect(Math.hypot(...t.velocityNed)).toBeLessThan(1e-6);
  });

  test("a belly landing is a crash: a main wing tip is the first to touch", () => {
    const { model } = compileExampleAircraft();
    // Lying level, belly down (attitude identity: body FRD = NED), dropped gently from 2 cm.
    const physics = new RigidBodyPhysics(model);
    const lowest = Math.max(...model.contacts.map((c) => c.positionBody[2] - model.cgBody[2]));
    let t = physics.reset(
      { positionNed: [0, 0, -lowest - 0.02], attitudeNedFrd: quatFromAxisAngle([0, 0, 1], 0) },
      STANDARD_ENVIRONMENT,
    );
    let crash: ReturnType<typeof detectCrash>;
    for (let i = 0; i < 1200 && crash === undefined; i++) {
      const before = t;
      t = physics.step(1 / 1200, {}, STANDARD_ENVIRONMENT);
      crash = detectCrash(model, t, {}, undefined, before);
    }
    expect(crash?.contactKind).toBe("structure");
    // The lower main X tips: 0.25 · cos 45° = 0.177 m below the centreline.
    expect(model.contacts[crash?.contactIndex ?? 0]?.positionBody[2]).toBeCloseTo(
      0.25 * Math.SQRT1_2,
      12,
    );
  });
});

describe("examples/x-wing-tailsitter (the old template stays)", () => {
  test("compiles into a quad X tailsitter SimModel of about 1.1 kg", () => {
    const { model, warnings } = compileExampleAircraft("x-wing-tailsitter");
    expect(() => checkSimModel(model)).not.toThrow();
    expect(() => checkQuadXTailsitter(model)).not.toThrow();
    // Parts and the hand-entered structure: 0.202 + 0.02 + 4 · 0.0164 + 0.81 = 1.0976 kg;
    // x = (0.202 · -0.12 + 0.02 · -0.15 + 0.0656 · -0.03 + 0.81 · -0.145) / 1.0976
    //   = -0.146658 / 1.0976 = -0.1336170.
    expect(model.massKg).toBeCloseTo(1.0976, 12);
    expect(model.cgBody[0]).toBeCloseTo(-0.133617, 6);
    expect(warnings).toEqual([]);
    expect(() => COPTER_TAILSITTER.params(model)).not.toThrow();
  });

  test("rest height: the CG above the lowest gear contact", () => {
    expect(tailsitterRestHeightM(XWING_TAILSITTER)).toBeCloseTo(XWING_REST_HEIGHT_M, 12);
    // Trailing edge at -(0.08 + 0.16) = -0.24 m, CG at -0.133617 m.
    expect(tailsitterRestHeightM(compileExampleAircraft("x-wing-tailsitter").model)).toBeCloseTo(
      0.106383,
      6,
    );
  });
});
