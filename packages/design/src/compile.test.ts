import { AircraftFileError } from "@drone-sim/aircraft";
import { describe, expect, test } from "vitest";
import { cgInsideRotors, compileAircraft, compileSimModel, thrustToWeight } from "./compile.js";
import type { Mat3, Rotor, SimModel, Vec3 } from "./sim-model.js";
import { loadAircraft } from "./templates.js";
import { linearLift, tablesOf } from "./test-tables.js";

const params = {
  span_m: 0.52,
  root_chord_m: 0.12,
  tip_chord_m: 0.08,
  x_angle_deg: 90,
  motor_radius_m: 0.16,
  motor_setback_m: 0.03,
  wing_setback_m: 0.08,
};

interface Options {
  batteryAt?: Vec3;
  testCells?: number;
  points?: string;
  mounts?: string;
}

/**
 * An X-wing with a 0.12 kg, 0.1 × 0.04 × 0.02 m battery and four 0.05 kg motors 0.16 m from the
 * centreline at ±45° (y, z = ±0.113137), 0.03 m behind the nose.
 */
function file(o: Options = {}): string {
  const [x, y, z] = o.batteryAt ?? [-0.1, 0, 0];
  return `
format: drone-sim/aircraft
version: 1
name: t
skeleton:
  template: x-wing-tailsitter
  params: ${JSON.stringify(params)}
parts:
  pack:
    kind: battery
    mass_kg: 0.12
    size_m: [0.1, 0.04, 0.02]
    capacity_ah: 1.5
    cells: 4
    nominal_voltage_v: 14.8
    discharge_c: 45
  prop:
    kind: propulsion
    mass_kg: 0.05
    kv_rpm_per_v: 2450
    prop_diameter_m: 0.127
    test: { cells: ${o.testCells ?? 4}, points: ${o.points ?? "[[0.5, 1, 3], [1, 10, 40]]"} }
mounts:
  - { id: bat, part: pack, position_m: [${x}, ${y}, ${z}] }
  - { id: m1, part: prop, slot: motor_1 }
  - { id: m2, part: prop, slot: motor_2 }
  - { id: m3, part: prop, slot: motor_3 }
  - { id: m4, part: prop, slot: motor_4 }
${o.mounts ?? ""}
firmware: { profile: ardupilot-copter-tailsitter }
`;
}

const compile = (o: Options = {}, structure?: Parameters<typeof compileAircraft>[1]) =>
  compileAircraft(loadAircraft(file(o)), structure);

function expectMat(actual: Mat3, expected: Mat3, digits = 10) {
  actual.forEach((row, i) => {
    row.forEach((x, j) => {
      expect(x, `[${i}][${j}]`).toBeCloseTo(expected[i]?.[j] ?? Number.NaN, digits);
    });
  });
}

const R = 0.16 * Math.SQRT1_2;

describe("compileAircraft: mass properties", () => {
  test("symmetric layout: CG on the centreline, hand-calculated inertia", () => {
    const { model } = compile();
    // m = 0.12 + 4 · 0.05 = 0.32; x = (0.12 · -0.1 + 0.2 · -0.03) / 0.32 = -0.05625.
    expect(model.massKg).toBeCloseTo(0.32, 12);
    expect(model.cgBody[0]).toBeCloseTo(-0.05625, 12);
    expect(model.cgBody[1]).toBeCloseTo(0, 12);
    expect(model.cgBody[2]).toBeCloseTo(0, 12);
    // Battery box about its centre (0.12/12 · ...): 0.00002, 0.000104, 0.000116.
    // Ixx = 0.00002 + motors 0.2 · (y² + z²) = 0.2 · 0.0256 → 0.00514.
    // Iyy = 0.000104 + 0.12 · 0.04375² + 0.2 · (0.02625² + 0.0128)
    //     = 0.000104 + 0.000229688 + 0.002697813 = 0.0030315.
    // Izz = 0.000116 + 0.000229688 + 0.002697813 = 0.0030435.
    expectMat(model.inertiaBody, [
      [0.00514, 0, 0],
      [0, 0.0030315, 0],
      [0, 0, 0.0030435],
    ]);
  });

  test("shifted battery: the CG follows it, and x-y couple", () => {
    const { model } = compile({ batteryAt: [-0.1, 0.04, 0] });
    // y = 0.12 · 0.04 / 0.32 = 0.015.
    expect(model.cgBody[0]).toBeCloseTo(-0.05625, 12);
    expect(model.cgBody[1]).toBeCloseTo(0.015, 12);
    // Ixx = 0.00514 + 0.12 · 0.04² - 0.32 · 0.015² = 0.00514 + 0.000192 - 0.000072 = 0.00526.
    // Izz = 0.0030435 + 0.000192 - 0.000072 = 0.0031635; Iyy does not see y.
    // Ixy = -Σ m·dx·dy: battery 0.12 · -0.04375 · 0.025 = -0.00013125; motors
    // 0.05 · 0.02625 · Σdy = 0.05 · 0.02625 · (4 · -0.015) = -0.00007875; Ixy = 0.00021.
    expectMat(model.inertiaBody, [
      [0.00526, 0.00021, 0],
      [0.00021, 0.0030315, 0],
      [0, 0, 0.0031635],
    ]);
  });

  test("the structure contribution adds its mass, moment and own inertia", () => {
    const { model } = compile(
      {},
      {
        structure: {
          massKg: 0.18,
          cgBody: [-0.12, 0, 0],
          inertiaBody: [
            [0.001, 0, 0],
            [0, 0.002, 0],
            [0, 0, 0.003],
          ],
        },
      },
    );
    // m = 0.5; x = (-0.018 - 0.18 · 0.12) / 0.5 = -0.0792. Everything on the x axis adds to
    // Ixx unchanged: 0.00514 + 0.001 = 0.00614.
    expect(model.massKg).toBeCloseTo(0.5, 12);
    expect(model.cgBody[0]).toBeCloseTo(-0.0792, 12);
    expect(model.inertiaBody[0][0]).toBeCloseTo(0.00614, 10);
  });

  test("the file's hand-entered structure counts the same way", () => {
    const text = `${file()}structure:
  mass_kg: 0.18
  cg_m: [-0.12, 0, 0]
  inertia_kg_m2: [[0.001, 0, 0], [0, 0.002, 0], [0, 0, 0.003]]
`;
    const { model } = compileAircraft(loadAircraft(text));
    // As in the test above.
    expect(model.massKg).toBeCloseTo(0.5, 12);
    expect(model.cgBody[0]).toBeCloseTo(-0.0792, 12);
    expect(model.inertiaBody[0][0]).toBeCloseTo(0.00614, 10);
  });

  test("without inertia the file's structure is a point mass", () => {
    const text = `${file()}structure: { mass_kg: 0.18, cg_m: [-0.12, 0, 0] }\n`;
    // Ixx: on the x axis, a point mass adds nothing: 0.00514.
    // Iyy: parts 0.0030315 about x = -0.05625 move to -0.0792: + 0.32 · 0.02295² = 0.000168545;
    // the structure: 0.18 · 0.0408² = 0.000299635. Iyy = 0.00349968.
    const { model } = compileAircraft(loadAircraft(text));
    expect(model.inertiaBody[0][0]).toBeCloseTo(0.00514, 10);
    expect(model.inertiaBody[1][1]).toBeCloseTo(0.00349968, 8);
  });

  test("the mass bake's structure replaces the file's", () => {
    const text = `${file()}structure: { mass_kg: 5, cg_m: [-0.5, 0, 0] }\n`;
    const { model } = compileAircraft(loadAircraft(text), {
      structure: {
        massKg: 0.18,
        cgBody: [-0.12, 0, 0],
        inertiaBody: [
          [0.001, 0, 0],
          [0, 0.002, 0],
          [0, 0, 0.003],
        ],
      },
    });
    expect(model.massKg).toBeCloseTo(0.5, 12);
    expect(model.cgBody[0]).toBeCloseTo(-0.0792, 12);
  });

  test("an unmounted part does not count", () => {
    const text = file().replace("parts:\n", "parts:\n  spare: { kind: component, mass_kg: 1 }\n");
    expect(compileSimModel(loadAircraft(text)).massKg).toBeCloseTo(0.32, 12);
  });
});

describe("compileAircraft: rotors, contacts, battery", () => {
  test("a rotor per motor slot, with the slot's actuator, position, axis and spin", () => {
    const { model } = compile();
    const expected = [
      ["motor1", R, R, 1],
      ["motor2", -R, -R, 1],
      ["motor3", -R, R, -1],
      ["motor4", R, -R, -1],
    ] as const;
    expect(model.rotors).toHaveLength(4);
    model.rotors.forEach((r: Rotor, i) => {
      const [id, y, z, spin] = expected[i] ?? ["", 0, 0, 1];
      expect(r.actuatorId).toBe(id);
      expect(r.positionBody[0]).toBeCloseTo(-0.03, 12);
      expect(r.positionBody[1]).toBeCloseTo(y, 12);
      expect(r.positionBody[2]).toBeCloseTo(z, 12);
      expect(r.thrustAxisBody).toEqual([1, 0, 0]);
      expect(r.spin).toBe(spin);
      expect(r.thrustCurveN).toEqual([
        [0, 0],
        [0.5, 1],
        [1, 10],
      ]);
    });
  });

  test("contacts: gear at the tips' trailing edges, structure at the nose and leading edges", () => {
    const { model } = compile();
    const gear = model.contacts.filter((c) => c.kind === "gear");
    const structure = model.contacts.filter((c) => c.kind === "structure");
    expect(gear).toHaveLength(4);
    expect(structure).toHaveLength(5);
    // Trailing edge 0.08 + 0.12 = 0.2 m behind the nose; tip leading edge 0.2 - 0.08 = 0.12.
    for (const c of gear) expect(c.positionBody[0]).toBeCloseTo(-0.2, 12);
    expect(structure[0]?.positionBody).toEqual([0, 0, 0]);
    for (const c of structure.slice(1)) expect(c.positionBody[0]).toBeCloseTo(-0.12, 12);
    for (const c of model.contacts) expect(c.stiffnessNPerM).toBe(2000);
  });

  test("battery: capacity from the part, LiPo cell curve times the cell count", () => {
    const { battery } = compile().model;
    expect(battery.capacityAh).toBe(1.5);
    // 4 cells: 4 · 3.3, 4 · 3.6, 4 · 4.05, 4 · 4.2 V; 4 · 0.01 Ω.
    battery.openCircuitVoltageV.forEach(([soc, v], i) => {
      const [s, e] = (
        [
          [0, 13.2],
          [0.1, 14.4],
          [0.9, 16.2],
          [1, 16.8],
        ] as const
      )[i] ?? [0, 0];
      expect(soc).toBe(s);
      expect(v).toBeCloseTo(e, 12);
    });
    expect(battery.internalResistanceOhm).toBeCloseTo(0.04, 12);
  });

  test.each([
    ["no battery", file().replace(/ {2}- \{ id: bat.*\n/, ""), "mounts: no battery is mounted"],
    [
      "two batteries",
      file({ mounts: "  - { id: bat2, part: pack, position_m: [-0.15, 0, 0] }" }),
      "mounts: exactly one battery must be mounted",
    ],
  ])("rejects %s", (_name, text, message) => {
    const loaded = loadAircraft(text);
    expect(() => compileAircraft(loaded)).toThrow(AircraftFileError);
    expect(() => compileAircraft(loaded)).toThrow(message);
  });
});

/** A structure without inertia at x = -0.1, to add mass. */
const ZERO_BODY = {
  massKg: 0,
  cgBody: [-0.1, 0, 0] as Vec3,
  inertiaBody: [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
  ] as Mat3,
};

describe("design warnings", () => {
  test("none for a balanced design", () => {
    expect(compile().warnings).toEqual([]);
  });

  test("thrust-to-weight: 4 · 10 N against 0.32 kg is 12.75; with 5 kg more it is 0.767", () => {
    expect(thrustToWeight(compile().model)).toBeCloseTo(40 / (0.32 * 9.80665), 12);
    const heavy = compile({}, { structure: { ...ZERO_BODY, massKg: 5 } });
    expect(thrustToWeight(heavy.model)).toBeCloseTo(40 / (5.32 * 9.80665), 12);
    expect(heavy.warnings.map((w) => w.code)).toEqual(["thrust-to-weight"]);
    expect(heavy.warnings[0]?.message).toContain("0.77");
  });

  test("CG outside the rotors: a battery 0.5 m out on the right wing", () => {
    // y = 0.12 · 0.5 / 0.32 = 0.1875, beyond the motors at y = ±0.113.
    const { warnings } = compile({ batteryAt: [-0.1, 0.5, 0] });
    expect(warnings.map((w) => w.code)).toEqual(["cg-outside-rotors"]);
  });

  test("propulsion test on other cells than the battery: one warning per part", () => {
    const { warnings } = compile({ testCells: 3 });
    expect(warnings).toEqual([
      expect.objectContaining({ code: "test-cells", path: "parts.prop.test.cells" }),
    ]);
  });

  test("propulsion test that ends below full throttle", () => {
    const { warnings } = compile({ points: "[[0.5, 1, 3], [0.8, 10, 40]]" });
    expect(warnings).toEqual([
      expect.objectContaining({ code: "test-range", path: "parts.prop.test.points" }),
    ]);
  });

  describe("CG against the neutral point (with aero tables)", () => {
    // C_L = 0.08·α, C_m about the reference point 0.004·α, c̄ = 0.1 m: the neutral point is
    // 0.1 · 0.004 / 0.08 = 0.005 m ahead of the reference point. The CG is at x = -0.05625.
    const withNeutralPointAt = (x: number) =>
      compile(
        {},
        { aero: tablesOf(linearLift(), (a) => 0.004 * a, { pointBody: [x - 0.005, 0, 0] }) },
      );

    test("the CG 1 cm behind the neutral point: statically unstable, a warning", () => {
      const { warnings } = withNeutralPointAt(-0.04625);
      expect(warnings.map((w) => w.code)).toEqual(["cg-behind-neutral-point"]);
      // (-0.05625 + 0.04625) / 0.1 = -10 % of the mean chord
      expect(warnings[0]?.message).toContain("1.0 cm behind the neutral point (x -0.046 m");
      expect(warnings[0]?.message).toContain("static margin -10 %");
    });

    test("the CG 1 cm ahead of the neutral point: no warning", () => {
      expect(withNeutralPointAt(-0.06625).warnings).toEqual([]);
    });

    test("without tables there is no neutral point to compare with", () => {
      expect(compile().warnings).toEqual([]);
    });
  });
});

describe("cgInsideRotors", () => {
  const rotor = (y: number, z: number, axis: Vec3 = [1, 0, 0]): Rotor => ({
    actuatorId: "m",
    positionBody: [0, y, z],
    thrustAxisBody: axis,
    spin: 1,
    thrustCurveN: [
      [0, 0],
      [1, 1],
    ],
    torqueCurveNm: [
      [0, 0],
      [1, 0],
    ],
    currentCurveA: [
      [0, 0],
      [1, 0],
    ],
  });
  const withCg = (cg: Vec3, rotors: Rotor[]): SimModel => ({
    ...compile().model,
    cgBody: cg,
    rotors,
  });
  const square = [rotor(0.1, 0.1), rotor(-0.1, -0.1), rotor(-0.1, 0.1), rotor(0.1, -0.1)];

  test("inside, on an edge, outside; the position along the thrust axis does not matter", () => {
    expect(cgInsideRotors(withCg([-0.5, 0.09, 0.09], square))).toBe(true);
    expect(cgInsideRotors(withCg([0, 0.1, 0], square))).toBe(false);
    expect(cgInsideRotors(withCg([0, 0.11, 0], square))).toBe(false);
  });

  test("does not apply to one rotor or rotors in a line (no footprint to balance in two axes)", () => {
    expect(cgInsideRotors(withCg([0, 0, 0], [rotor(0, 0)]))).toBe(undefined);
    expect(cgInsideRotors(withCg([0, 0, 0], [rotor(-0.1, 0), rotor(0.1, 0)]))).toBe(undefined);
    const line = [rotor(-0.1, 0), rotor(0, 0), rotor(0.1, 0)];
    expect(cgInsideRotors(withCg([0, 0.05, 0], line))).toBe(undefined);
  });

  test("does not apply to rotors with different thrust axes, or to none", () => {
    expect(cgInsideRotors(withCg([0, 0, 0], [rotor(0.1, 0), rotor(-0.1, 0, [0, 0, -1])]))).toBe(
      undefined,
    );
    expect(cgInsideRotors(withCg([0, 0, 0], []))).toBe(undefined);
    // Opposed axes on one line are not parallel thrust either.
    const opposed = [
      rotor(0.1, 0.1),
      rotor(-0.1, -0.1, [-1, 0, 0]),
      rotor(-0.1, 0.1),
      rotor(0.1, -0.1),
    ];
    expect(cgInsideRotors(withCg([0, 0, 0], opposed))).toBe(undefined);
  });
});
