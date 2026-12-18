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
    const slots = expand().slots.filter((s) => s.kind === "motor");
    expect(expand().slots).toHaveLength(4);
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

describe("x-tail-tailsitter", () => {
  const xTail = {
    body_length_m: 0.5,
    body_diameter_m: 0.1,
    wing_span_m: 0.6,
    wing_root_chord_m: 0.12,
    wing_tip_chord_m: 0.08,
    wing_sweep_deg: 45,
    wing_x_angle_deg: 90,
    wing_position: 0.5,
    tail_span_m: 0.3,
    tail_chord_m: 0.06,
    tail_x_angle_deg: 90,
    tail_flap_chord_fraction: 0.5,
  };
  const expandX = (changes: Record<string, unknown> = {}) =>
    expandSkeleton({ template: "x-tail-tailsitter", params: { ...xTail, ...changes } });
  const s = Math.SQRT1_2;
  const close = (actual: readonly number[] | undefined, expected: readonly number[]) => {
    expect(actual).toHaveLength(expected.length);
    expected.forEach((e, i) => {
      expect(actual?.[i], `[${i}]`).toBeCloseTo(e, 12);
    });
  };

  test("a fuselage from the nose datum back to the body length", () => {
    expect(expandX().fuselage).toEqual({
      noseBody: [0, 0, 0],
      tailBody: [-0.5, 0, 0],
      diameterM: 0.1,
    });
  });

  test("main X: roots on the body surface at the given position, swept tips", () => {
    // Root chord middle at 0.5 · 0.5 = 0.25 m: leading edge -(0.25 - 0.06) = -0.19, trailing
    // edge -0.31, on the body surface r = 0.05. Panel 0.3 - 0.05 = 0.25 m long, swept 45°: tip
    // leading edge -0.19 - 0.25 · tan 45° = -0.44, trailing edge -0.44 - 0.08 = -0.52, r = 0.3.
    const { wings } = expandX();
    const main = wings.slice(0, 4);
    expect(main.map((w) => w.id)).toEqual(["wing_1", "wing_2", "wing_3", "wing_4"]);
    const w = main[0];
    close(w?.rootLeadingEdge, [-0.19, 0.05 * s, 0.05 * s]);
    close(w?.rootTrailingEdge, [-0.31, 0.05 * s, 0.05 * s]);
    close(w?.tipLeadingEdge, [-0.44, 0.3 * s, 0.3 * s]);
    close(w?.tipTrailingEdge, [-0.52, 0.3 * s, 0.3 * s]);
    // The other panels mirror it in the X: (y, z) signs as the motors below.
    close(main[1]?.tipLeadingEdge, [-0.44, -0.3 * s, -0.3 * s]);
    close(main[2]?.tipLeadingEdge, [-0.44, -0.3 * s, 0.3 * s]);
    close(main[3]?.tipLeadingEdge, [-0.44, 0.3 * s, -0.3 * s]);
  });

  test("wing_position, wing_x_angle_deg and wing_sweep_deg move the main X", () => {
    // Position 0.4: middle at 0.2 m, leading edge -0.14. X angle 60°: y = r·sin 30°, z = r·cos 30°.
    const w = expandX({ wing_position: 0.4, wing_x_angle_deg: 60, wing_sweep_deg: 0 }).wings[0];
    close(w?.rootLeadingEdge, [-0.14, 0.05 * 0.5, 0.05 * (Math.sqrt(3) / 2)]);
    close(w?.tipLeadingEdge, [-0.14, 0.3 * 0.5, 0.3 * (Math.sqrt(3) / 2)]);
  });

  test("tail X: arms flush with the end of the body, a flap on each trailing edge", () => {
    // Trailing edge at -0.5, leading edge -0.5 + 0.06 = -0.44, hinge -0.5 + 0.5 · 0.06 = -0.47;
    // from the body surface r = 0.05 to the tip r = 0.15.
    const { wings, flaps } = expandX();
    const tail = wings.slice(4);
    expect(tail.map((w) => w.id)).toEqual(["tail_1", "tail_2", "tail_3", "tail_4"]);
    close(tail[0]?.rootLeadingEdge, [-0.44, 0.05 * s, 0.05 * s]);
    close(tail[0]?.tipTrailingEdge, [-0.5, 0.15 * s, 0.15 * s]);
    expect(flaps?.map((f) => [f.id, f.wingId])).toEqual([
      ["flap_1", "tail_1"],
      ["flap_2", "tail_2"],
      ["flap_3", "tail_3"],
      ["flap_4", "tail_4"],
    ]);
    const f = flaps?.[1];
    close(f?.rootLeadingEdge, [-0.47, -0.05 * s, -0.05 * s]);
    close(f?.rootTrailingEdge, [-0.5, -0.05 * s, -0.05 * s]);
    close(f?.tipLeadingEdge, [-0.47, -0.15 * s, -0.15 * s]);
    close(f?.tipTrailingEdge, [-0.5, -0.15 * s, -0.15 * s]);
    expect(flaps?.map((x) => [x.actuatorId, x.chordFraction])).toEqual([
      ["flap1", 0.5],
      ["flap2", 0.5],
      ["flap3", 0.5],
      ["flap4", 0.5],
    ]);
  });

  test("a flap slot per flap, its servo at the middle of the hinge line (#35)", () => {
    const flapSlots = expandX().slots.filter((x) => x.kind === "flap");
    expect(flapSlots.map((x) => [x.id, x.flapId, x.actuatorId])).toEqual([
      ["flap_1", "flap_1", "flap1"],
      ["flap_2", "flap_2", "flap2"],
      ["flap_3", "flap_3", "flap3"],
      ["flap_4", "flap_4", "flap4"],
    ]);
    // Hinge at x = -0.47 from r = 0.05 to 0.15: the middle at r = 0.1, arm 3 (y < 0, z > 0).
    close(flapSlots[2]?.positionBody, [-0.47, -0.1 * s, 0.1 * s]);
  });

  test("a motor at each tail tip, thrusting along the nose, numbered like ArduPilot's quad X", () => {
    const r = 0.15 * s;
    const expected = [
      [r, r, 1],
      [-r, -r, 1],
      [-r, r, -1],
      [r, -r, -1],
    ] as const;
    const slots = expandX().slots.filter((x) => x.kind === "motor");
    expect(slots.map((x) => x.actuatorId)).toEqual(["motor1", "motor2", "motor3", "motor4"]);
    slots.forEach((slot, i) => {
      const [y, z, spin] = expected[i] ?? [0, 0, 0];
      close(slot.positionBody, [-0.44, y, z]);
      expect(slot.spin).toBe(spin);
      expect(slot.thrustAxisBody).toEqual([1, 0, 0]);
    });
    // tail_x_angle_deg 60: y = 0.15 · sin 30°.
    expect(expandX({ tail_x_angle_deg: 60 }).slots[0]?.positionBody[1]).toBeCloseTo(0.075, 12);
  });

  test("stands on the tail tips; the nose and every other tip are structure", () => {
    const { wings, contacts } = expandX();
    const [main, tail] = [wings.slice(0, 4), wings.slice(4)];
    expect(contacts.filter((c) => c.kind === "gear").map((c) => c.positionBody)).toEqual(
      tail.map((w) => w.tipTrailingEdge),
    );
    expect(contacts.filter((c) => c.kind === "structure").map((c) => c.positionBody)).toEqual([
      [0, 0, 0],
      ...tail.map((w) => w.tipLeadingEdge),
      ...main.flatMap((w) => [w.tipLeadingEdge, w.tipTrailingEdge]),
    ]);
  });

  test("lying on its belly, the main X's lower tips touch first: a crash", () => {
    // Lying flat, belly (+z) down: the lowest point is the largest z. The main wing's lower tips
    // (z = 0.3 · cos 45° = 0.212) reach further than the tail's (0.106) and the body (0.05).
    const { contacts } = expandX();
    const lowest = Math.max(...contacts.map((c) => c.positionBody[2]));
    const atLowest = contacts.filter((c) => c.positionBody[2] > lowest - 1e-9);
    expect(lowest).toBeCloseTo(0.3 * s, 12);
    expect(atLowest.length).toBeGreaterThan(0);
    expect(atLowest.every((c) => c.kind === "structure")).toBe(true);
  });

  test.each([
    [{ body_length_m: 0 }, "skeleton.params.body_length_m"],
    [{ wing_tip_chord_m: 0.2 }, "skeleton.params.wing_tip_chord_m"],
    [{ wing_span_m: 0.1 }, "skeleton.params.wing_span_m"],
    [{ tail_span_m: 0.08 }, "skeleton.params.tail_span_m"],
    [{ wing_position: 0.1 }, "skeleton.params.wing_position"],
    [{ wing_position: 1 }, "skeleton.params.wing_position"],
    // Root chord ends at 0.85 · 0.5 + 0.06 = 0.485 m, behind the tail's leading edge at 0.44 m.
    [{ wing_position: 0.85 }, "skeleton.params.wing_position"],
    [{ tail_chord_m: 0.5 }, "skeleton.params.tail_chord_m"],
    [{ tail_x_angle_deg: 0 }, "skeleton.params.tail_x_angle_deg"],
    [{ tail_flap_chord_fraction: 1 }, "skeleton.params.tail_flap_chord_fraction"],
    [{ motor_radius_m: 0.1 }, "skeleton.params.motor_radius_m"],
  ])("rejects %j", (changes, path) => {
    expect(() => expandX(changes)).toThrow(path);
  });

  test("the old template still expands, without a fuselage or flaps", () => {
    const old = expand();
    expect(old.fuselage).toBeUndefined();
    expect(old.flaps).toBeUndefined();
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
