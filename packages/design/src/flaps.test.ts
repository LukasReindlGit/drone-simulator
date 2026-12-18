import { AircraftFileError } from "@drone-sim/aircraft";
import { describe, expect, test } from "vitest";
import { compileSimModel } from "./compile.js";
import { panelGeometry } from "./flaps.js";
import { loadAircraft } from "./templates.js";

const s = Math.SQRT1_2;

/** A double-X tailsitter with round numbers: tail arms from r = 0.05 to 0.15, chord 0.06. */
const file = (servoMounts: string) => `
format: drone-sim/aircraft
version: 1
name: t
skeleton:
  template: x-tail-tailsitter
  params:
    body_length_m: 0.5
    body_diameter_m: 0.1
    wing_span_m: 0.6
    wing_root_chord_m: 0.12
    wing_tip_chord_m: 0.08
    wing_sweep_deg: 45
    wing_x_angle_deg: 90
    wing_position: 0.5
    tail_span_m: 0.3
    tail_chord_m: 0.06
    tail_x_angle_deg: 90
    tail_flap_chord_fraction: 0.25
parts:
  battery:
    kind: battery
    mass_kg: 0.2
    size_m: [0.1, 0.03, 0.03]
    capacity_ah: 1.5
    cells: 4
    nominal_voltage_v: 14.8
    discharge_c: 75
  prop:
    kind: propulsion
    mass_kg: 0.03
    kv_rpm_per_v: 2450
    prop_diameter_m: 0.1
    test: { cells: 4, points: [[0.5, 3, 3], [1, 10, 40]] }
  servo: { kind: servo, mass_kg: 0.005, speed_s_per_60deg: 0.1 }
  fc: { kind: component, mass_kg: 0.01 }
mounts:
  - { id: bat, part: battery, position_m: [-0.2, 0, 0] }
  - { id: m1, part: prop, slot: motor_1 }
  - { id: m2, part: prop, slot: motor_2 }
  - { id: m3, part: prop, slot: motor_3 }
  - { id: m4, part: prop, slot: motor_4 }
${servoMounts}
firmware: { profile: ardupilot-copter-tailsitter }
`;

const FOUR_SERVOS = [1, 2, 3, 4]
  .map((i) => `  - { id: s${i}, part: servo, slot: flap_${i}, deflection_deg: [-20, 30] }`)
  .join("\n");

describe("flap slots in the aircraft file (#35)", () => {
  test("a servo with its travel in each flap slot loads", () => {
    const loaded = loadAircraft(file(FOUR_SERVOS));
    expect(loaded.aircraft.mounts.filter((m) => m.part === "servo")).toHaveLength(4);
  });

  test.each([
    [
      "  - { id: s1, part: servo, slot: flap_1 }",
      'mounts[5]: a servo in flap slot "flap_1" needs deflection_deg: [min, max]',
    ],
    [
      "  - { id: s1, part: fc, slot: flap_1, deflection_deg: [-20, 20] }",
      'mounts[5].part: slot "flap_1" takes a part of kind servo',
    ],
    [
      "  - { id: s1, part: servo, position_m: [-0.4, 0, 0] }",
      "mounts[5].part: a part of kind servo must be mounted in a flap slot",
    ],
    [
      "  - { id: s1, part: servo, slot: motor_1, deflection_deg: [-20, 20] }",
      'mounts[5].slot: slot "motor_1" is already taken',
    ],
    [
      "  - { id: s1, part: servo, slot: flap_9, deflection_deg: [-20, 20] }",
      'mounts[5].slot: the skeleton has no slot "flap_9"',
    ],
  ])("rejects %s", (mounts, message) => {
    expect(() => loadAircraft(file(mounts))).toThrow(AircraftFileError);
    expect(() => loadAircraft(file(mounts))).toThrow(message);
  });

  test("deflection limits on a motor's mount are rejected", () => {
    const text = file("").replace("slot: motor_1 }", "slot: motor_1, deflection_deg: [-20, 20] }");
    expect(() => loadAircraft(text)).toThrow(
      "mounts[1].deflection_deg: only for a servo in a flap slot",
    );
  });
});

describe("panelGeometry", () => {
  test("a tail arm by hand", () => {
    // Arm 1 of the file above: root at r = 0.05, tip at r = 0.15 along (0, s, s), leading edge
    // x = -0.44, trailing edge -0.5. Span 0.1, chord 0.06: S = 0.006 m², mean chord 0.06,
    // aspect ratio 2·0.1²/0.006 = 3.333. Rectangular, so the centroid is at mid-span (r = 0.1),
    // and the quarter chord at x = -0.44 - 0.015 = -0.455.
    const tail = loadAircraft(file("")).skeleton.wings.find((w) => w.id === "tail_1");
    if (tail === undefined) throw new Error("no tail_1");
    const g = panelGeometry(tail);
    expect(g.chordAxisBody[0]).toBeCloseTo(-1, 12);
    expect(g.panelAreaM2).toBeCloseTo(0.006, 12);
    expect(g.panelChordM).toBeCloseTo(0.06, 12);
    expect(g.aspectRatio).toBeCloseTo(0.02 / 0.006, 12);
    [-0.455, 0.1 * s, 0.1 * s].forEach((x, i) => {
      expect(g.forcePointBody[i]).toBeCloseTo(x, 12);
    });
  });

  test("a tapered, swept panel: the centroid's span station and the span across the chord", () => {
    // Root chord 0.2 at y = 0, tip chord 0.1 at y = 1, leading edge swept back by 0.3.
    // Span across the chord axis (-1, 0, 0): 1. Area (0.2 + 0.1)/2 = 0.15, mean chord 0.15,
    // aspect ratio 2/0.15. Centroid station η = (0.2 + 0.2)/(3 · 0.3) = 4/9: leading edge
    // x = -0.3·4/9, chord 0.2 - 0.1·4/9, quarter chord 0.25 of it further back.
    const g = panelGeometry({
      id: "w",
      rootLeadingEdge: [0, 0, 0],
      rootTrailingEdge: [-0.2, 0, 0],
      tipLeadingEdge: [-0.3, 1, 0],
      tipTrailingEdge: [-0.4, 1, 0],
    });
    const eta = 4 / 9;
    expect(g.panelAreaM2).toBeCloseTo(0.15, 12);
    expect(g.panelChordM).toBeCloseTo(0.15, 12);
    expect(g.aspectRatio).toBeCloseTo(2 / 0.15, 12);
    expect(g.forcePointBody[0]).toBeCloseTo(-0.3 * eta - 0.25 * (0.2 - 0.1 * eta), 12);
    expect(g.forcePointBody[1]).toBeCloseTo(eta, 12);
  });
});

describe("flaps in the SimModel", () => {
  test("a flap actuator per servo, in flap order, with the servo's rate and the travel", () => {
    const model = compileSimModel(loadAircraft(file(FOUR_SERVOS)));
    expect(model.flaps?.map((f) => f.actuatorId)).toEqual(["flap1", "flap2", "flap3", "flap4"]);
    const f = model.flaps?.[0];
    // 60° in 0.1 s: (π/3)/0.1 rad/s.
    expect(f?.rateRadPerS).toBeCloseTo(Math.PI / 3 / 0.1, 12);
    expect(f?.minDeflectionRad).toBeCloseTo((-20 * Math.PI) / 180, 12);
    expect(f?.maxDeflectionRad).toBeCloseTo((30 * Math.PI) / 180, 12);
    expect(f?.chordFraction).toBe(0.25);
    // The hinge from root to tip of arm 1: along (0, s, s).
    [0, s, s].forEach((x, i) => {
      expect(f?.hingeAxisBody[i]).toBeCloseTo(x, 12);
    });
    expect(f?.panelAreaM2).toBeCloseTo(0.006, 12);
    // The propeller at the tip's leading edge blows over the arm behind it.
    expect(f?.washed.map((w) => w.rotor)).toEqual([0]);
    expect(f?.washed[0]?.areaM2).toBeGreaterThan(0);
    expect(f?.washed[0]?.areaM2).toBeLessThan(0.006);
  });

  test("only flaps with a servo move; none: no flaps in the model", () => {
    const two = FOUR_SERVOS.split("\n")
      .filter((l) => /flap_[24]/.test(l))
      .join("\n");
    expect(compileSimModel(loadAircraft(file(two))).flaps?.map((f) => f.actuatorId)).toEqual([
      "flap2",
      "flap4",
    ]);
    expect(compileSimModel(loadAircraft(file(""))).flaps).toBeUndefined();
  });

  test("a servo adds its mass at the middle of the hinge line", () => {
    const without = compileSimModel(loadAircraft(file("")));
    const one = FOUR_SERVOS.split("\n")[0] ?? "";
    const withOne = compileSimModel(loadAircraft(file(one)));
    expect(withOne.massKg - without.massKg).toBeCloseTo(0.005, 12);
    // Hinge at x = -0.5 + 0.25 · 0.06 = -0.485: the CG moves by 0.005·(-0.485 - x_cg)/m.
    const expected =
      (without.massKg * without.cgBody[0] + 0.005 * -0.485) / (without.massKg + 0.005);
    expect(withOne.cgBody[0]).toBeCloseTo(expected, 12);
  });
});
