import { AircraftFileError } from "@drone-sim/aircraft";
import { describe, expect, test } from "vitest";
import { expandSkeleton, loadAircraft } from "./templates.js";

const params = {
  span_m: 0.52,
  root_chord_m: 0.12,
  tip_chord_m: 0.08,
  x_angle_deg: 90,
  motor_radius_m: 0.16,
  motor_setback_m: 0.03,
  wing_setback_m: 0.08,
};
const expand = (changes: Record<string, unknown> = {}) =>
  expandSkeleton({ template: "x-wing-tailsitter", params: { ...params, ...changes } });

describe("x-wing-tailsitter", () => {
  test("motor slots of a regular X sit at 45°, numbered like ArduPilot's quad X", () => {
    const r = 0.16 * Math.SQRT1_2;
    const expected = [
      [r, r, 1],
      [-r, -r, 1],
      [-r, r, -1],
      [r, -r, -1],
    ] as const;
    const { slots } = expand();
    expect(slots.map((s) => s.id)).toEqual(["motor_1", "motor_2", "motor_3", "motor_4"]);
    expect(slots.map((s) => s.actuatorId)).toEqual(["motor1", "motor2", "motor3", "motor4"]);
    slots.forEach((slot, i) => {
      const [y, z, spin] = expected[i] ?? [0, 0, 0];
      expect(slot.positionBody[0]).toBeCloseTo(-0.03, 12);
      expect(slot.positionBody[1]).toBeCloseTo(y, 12);
      expect(slot.positionBody[2]).toBeCloseTo(z, 12);
      expect(slot.spin).toBe(spin);
      expect(slot.thrustAxisBody).toEqual([1, 0, 0]);
    });
  });

  test("x_angle_deg opens the angle around the belly axis", () => {
    // Half angle 30°: y = r·sin 30° = 0.08, z = r·cos 30°.
    const slot = expand({ x_angle_deg: 60 }).slots[0];
    expect(slot?.positionBody[1]).toBeCloseTo(0.08, 12);
    expect(slot?.positionBody[2]).toBeCloseTo(0.16 * (Math.sqrt(3) / 2), 12);
  });

  test("wings have the given chords and a straight trailing edge", () => {
    const tip = 0.26 * Math.SQRT1_2;
    const wing = expand().wings[0];
    expect(wing?.rootLeadingEdge).toEqual([-0.08, 0, 0]);
    expect(wing?.rootTrailingEdge[0]).toBeCloseTo(-0.2, 12);
    expect(wing?.tipLeadingEdge[0]).toBeCloseTo(-0.12, 12);
    expect(wing?.tipTrailingEdge[0]).toBeCloseTo(-0.2, 12);
    expect(wing?.tipTrailingEdge[1]).toBeCloseTo(tip, 12);
    expect(wing?.tipTrailingEdge[2]).toBeCloseTo(tip, 12);
  });

  test("stands on the tips' trailing edges; nose and tips' leading edges are structure", () => {
    const { wings, contacts } = expand();
    expect(contacts.filter((c) => c.kind === "gear").map((c) => c.positionBody)).toEqual(
      wings.map((w) => w.tipTrailingEdge),
    );
    expect(contacts.filter((c) => c.kind === "structure").map((c) => c.positionBody)).toEqual([
      [0, 0, 0],
      ...wings.map((w) => w.tipLeadingEdge),
    ]);
  });

  test.each([
    [{ spam_m: 1 }, "skeleton.params.spam_m"],
    [{ span_m: "wide" }, "skeleton.params.span_m"],
    [{ x_angle_deg: 180 }, "skeleton.params.x_angle_deg"],
    [{ tip_chord_m: 0.2 }, "skeleton.params.tip_chord_m"],
    [{ motor_radius_m: 0.3 }, "skeleton.params.motor_radius_m"],
  ])("rejects %j", (changes, path) => {
    expect(() => expand(changes)).toThrow(path);
  });

  test("rejects an unknown template", () => {
    expect(() => expandSkeleton({ template: "zeppelin", params: {} })).toThrow(
      'skeleton.template: unknown template "zeppelin"',
    );
  });
});

describe("loadAircraft", () => {
  const file = (mounts: string) => `
format: drone-sim/aircraft
version: 1
name: t
skeleton:
  template: x-wing-tailsitter
  params: ${JSON.stringify(params)}
parts:
  fc: { kind: component, mass_kg: 0.01 }
  prop:
    kind: propulsion
    mass_kg: 0.03
    kv_rpm_per_v: 2450
    prop_diameter_m: 0.127
    test: { cells: 4, points: [[0.5, 1, 3], [1, 10, 40]] }
mounts: ${mounts}
firmware: { profile: ardupilot-copter-tailsitter }
`;

  test("loads mounts in slots", () => {
    const loaded = loadAircraft(file("[{ id: m1, part: prop, slot: motor_1 }]"));
    expect(loaded.skeleton.slots).toHaveLength(4);
  });

  test.each([
    [
      "[{ id: m1, part: prop, slot: motor_9 }]",
      'mounts[0].slot: the skeleton has no slot "motor_9"',
    ],
    [
      "[{ id: a, part: prop, slot: motor_1 }, { id: b, part: prop, slot: motor_1 }]",
      'mounts[1].slot: slot "motor_1" is already taken',
    ],
    ["[{ id: m1, part: fc, slot: motor_1 }]", "mounts[0].part: slot"],
    [
      "[{ id: m1, part: prop, position_m: [0, 0, 0] }]",
      "mounts[0].part: a part of kind propulsion must be mounted in a motor slot",
    ],
  ])("rejects %s", (mounts, message) => {
    expect(() => loadAircraft(file(mounts))).toThrow(AircraftFileError);
    expect(() => loadAircraft(file(mounts))).toThrow(message);
  });
});
