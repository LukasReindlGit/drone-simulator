import { describe, expect, test } from "vitest";
import {
  type Aircraft,
  AircraftFileError,
  inertiaIsPhysical,
  type Migration,
  migrateDocument,
  parseAircraft,
  serializeAircraft,
} from "./index.js";

const VALID = `
format: drone-sim/aircraft
version: 1
name: test
skeleton:
  template: x-wing-tailsitter
  params: { span_m: 0.52 }
parts:
  battery:
    kind: battery
    mass_kg: 0.2
    size_m: [0.1, 0.03, 0.03]
    capacity_ah: 1.5
    cells: 4
    nominal_voltage_v: 14.8
    discharge_c: 75
  fc: { kind: component, mass_kg: 0.01 }
mounts:
  - { id: bat, part: battery, position_m: [-0.06, 0, 0], rotation_deg: [0, 0, 0] }
  - { id: fc, part: fc, slot: fc_1 }
firmware:
  profile: ardupilot-copter-tailsitter
  param_overrides: { Q_A_RAT_RLL_P: 0.18 }
`;

function issuesOf(text: string) {
  try {
    parseAircraft(text);
  } catch (e) {
    if (e instanceof AircraftFileError) return e.issues;
    throw e;
  }
  throw new Error("expected the file to be rejected");
}

describe("parseAircraft", () => {
  test("loads a valid file", () => {
    const aircraft = parseAircraft(VALID);
    expect(aircraft.name).toBe("test");
    expect(aircraft.parts.battery?.mass_kg).toBe(0.2);
    expect(aircraft.mounts.map((m) => m.id)).toEqual(["bat", "fc"]);
  });

  test("round-trips through serializeAircraft, keeping extensions", () => {
    const aircraft = parseAircraft(`${VALID}extensions:\n  experiment: { anything: [1, two] }\n`);
    expect(aircraft.extensions).toEqual({ experiment: { anything: [1, "two"] } });
    expect(parseAircraft(serializeAircraft(aircraft))).toEqual(aircraft);
  });

  test("a slot mount may carry deflection limits (#35)", () => {
    const text = VALID.replace("slot: fc_1", "slot: fc_1, deflection_deg: [-15, 25]");
    expect(parseAircraft(text).mounts[1]?.deflection_deg).toEqual([-15, 25]);
  });

  test("refuses to serialize an invalid aircraft", () => {
    const aircraft = { ...parseAircraft(VALID), name: "" } as Aircraft;
    expect(() => serializeAircraft(aircraft)).toThrow(AircraftFileError);
  });
});

describe("invalid files", () => {
  test.each([
    ["a short vector", "[-0.06, 0, 0]", "[-0.06, 0]", "mounts[0].position_m"],
    ["a long vector", "[-0.06, 0, 0]", "[-0.06, 0, 0, 1]", "mounts[0].position_m"],
    ["a string mass", "mass_kg: 0.2", "mass_kg: heavy", "parts.battery.mass_kg"],
    ["a negative mass", "mass_kg: 0.2", "mass_kg: -0.2", "parts.battery.mass_kg"],
    ["a NaN position", "[-0.06, 0, 0]", "[.nan, 0, 0]", "mounts[0].position_m[0]"],
    ["an unknown part kind", "kind: component", "kind: banana", "parts.fc.kind"],
    ["a dangling part reference", "part: fc,", "part: gps,", "mounts[1].part"],
    ["a duplicate mount id", "id: fc,", "id: bat,", "mounts[1].id"],
    ["slot and position", "slot: fc_1", "slot: fc_1, position_m: [0, 0, 0]", "mounts[1]"],
    ["neither slot nor position", ", slot: fc_1", "", "mounts[1]"],
    [
      "slot with rotation",
      "slot: fc_1",
      "slot: fc_1, rotation_deg: [0, 0, 0]",
      "mounts[1].rotation_deg",
    ],
    [
      "deflection limits on a free mount",
      "rotation_deg: [0, 0, 0] }",
      "rotation_deg: [0, 0, 0], deflection_deg: [-20, 20] }",
      "mounts[0].deflection_deg",
    ],
    [
      "a positive lower deflection limit",
      "slot: fc_1",
      "slot: fc_1, deflection_deg: [5, 20]",
      "mounts[1].deflection_deg[0]",
    ],
    [
      "a negative upper deflection limit",
      "slot: fc_1",
      "slot: fc_1, deflection_deg: [-20, -5]",
      "mounts[1].deflection_deg[1]",
    ],
    [
      "one deflection limit",
      "slot: fc_1",
      "slot: fc_1, deflection_deg: [-20]",
      "mounts[1].deflection_deg",
    ],
    ["another format", "drone-sim/aircraft", "drone-sim/boat", "format"],
    ["a text version", "version: 1", "version: one", "version"],
  ])("%s is rejected at %s", (_what, from, to, path) => {
    expect(VALID).toContain(from);
    expect(issuesOf(VALID.replace(from, to)).map((i) => i.path)).toContain(path);
  });

  test("the message names the path and the expected length", () => {
    expect(() => parseAircraft(VALID.replace("[-0.06, 0, 0]", "[-0.06, 0]"))).toThrow(
      "mounts[0].position_m: expected 3 numbers",
    );
  });

  test("all problems are reported at once", () => {
    const text = VALID.replace("mass_kg: 0.2", "mass_kg: -1").replace("cells: 4", "cells: 4.5");
    expect(issuesOf(text).map((i) => i.path)).toEqual(
      expect.arrayContaining(["parts.battery.mass_kg", "parts.battery.cells"]),
    );
  });

  test.each(["", "- a list", "a: [unclosed", "a: 1\na: 2", "a: *missing"])("%j", (text) => {
    expect(() => parseAircraft(text)).toThrow(AircraftFileError);
  });
});

describe("structure", () => {
  const STRUCTURE = `structure:
  mass_kg: 0.4
  cg_m: [-0.1, 0, 0]
  inertia_kg_m2: [[0.01, 0, 0], [0, 0.006, 0], [0, 0, 0.006]]
`;
  const WITH = `${VALID}${STRUCTURE}`;

  test("is optional, and loaded and kept when present", () => {
    expect(parseAircraft(VALID).structure).toBeUndefined();
    const aircraft = parseAircraft(WITH);
    expect(aircraft.structure).toEqual({
      mass_kg: 0.4,
      cg_m: [-0.1, 0, 0],
      inertia_kg_m2: [
        [0.01, 0, 0],
        [0, 0.006, 0],
        [0, 0, 0.006],
      ],
    });
    expect(parseAircraft(serializeAircraft(aircraft))).toEqual(aircraft);
  });

  test("the inertia is optional", () => {
    const text = WITH.replace(/ {2}inertia_kg_m2: .*\n/, "");
    expect(parseAircraft(text).structure).toEqual({ mass_kg: 0.4, cg_m: [-0.1, 0, 0] });
  });

  test.each([
    ["a zero mass", "mass_kg: 0.4", "mass_kg: 0", "structure.mass_kg"],
    ["a short CG", "cg_m: [-0.1, 0, 0]", "cg_m: [-0.1, 0]", "structure.cg_m"],
    ["two rows", "[[0.01, 0, 0], [0, 0.006, 0], ", "[[0.01, 0, 0], ", "structure.inertia_kg_m2"],
    ["a short row", "[0, 0.006, 0]", "[0, 0.006]", "structure.inertia_kg_m2[1]"],
    ["an asymmetric tensor", "[[0.01, 0, 0]", "[[0.01, 0.001, 0]", "structure.inertia_kg_m2[0][1]"],
    // 0.013 > 0.006 + 0.006: no body has one moment larger than the other two together.
    ["a moment above the sum", "[[0.01,", "[[0.013,", "structure.inertia_kg_m2"],
    ["a negative moment", "[0, 0, 0.006]]", "[0, 0, -0.006]]", "structure.inertia_kg_m2"],
  ])("%s is rejected at %s", (_what, from, to, path) => {
    expect(WITH).toContain(from);
    expect(issuesOf(WITH.replace(from, to)).map((i) => i.path)).toContain(path);
  });

  test("an unknown key is rejected", () => {
    expect(issuesOf(WITH.replace("mass_kg: 0.4", "mass_kg: 0.4\n  mass_g: 400"))).toContainEqual({
      path: "structure.mass_g",
      message: "unknown key",
    });
  });
});

describe("inertiaIsPhysical", () => {
  test.each([
    ["a point mass", [0, 0, 0], true],
    ["a thin rod along x", [0, 1, 1], true],
    ["a flat plate (Iz = Ix + Iy)", [1, 2, 3], true],
    ["a moment above the sum", [1, 2, 3.01], false],
    ["a negative moment", [-1, 2, 3], false],
  ])("%s, diagonal", (_what, [x, y, z], physical) => {
    expect(
      inertiaIsPhysical([
        [x as number, 0, 0],
        [0, y as number, 0],
        [0, 0, z as number],
      ]),
    ).toBe(physical);
  });

  test("a rotated tensor keeps its verdict", () => {
    // diag(1, 2, 3) turned 45° about z: [[1.5, -0.5, 0], [-0.5, 1.5, 0], [0, 0, 3]].
    expect(
      inertiaIsPhysical([
        [1.5, -0.5, 0],
        [-0.5, 1.5, 0],
        [0, 0, 3],
      ]),
    ).toBe(true);
    // A product of inertia too large for the moments: Σ has the eigenvalue 1 - 2 = -1.
    expect(
      inertiaIsPhysical([
        [1.5, -2, 0],
        [-2, 1.5, 0],
        [0, 0, 3],
      ]),
    ).toBe(false);
  });
});

describe("unknown keys", () => {
  test.each([
    ["at the top level", "name: test", "name: test\nnmae: typo", "nmae"],
    ["in the skeleton", "template:", "colour: red\n  template:", "skeleton.colour"],
    ["in a part", "cells: 4", "cells: 4\n    mass_g: 200", "parts.battery.mass_g"],
    ["in a mount", "id: bat,", "id: bat, posiiton_m: 1,", "mounts[0].posiiton_m"],
    ["in firmware", "profile:", "profle: x\n  profile:", "firmware.profle"],
  ])("%s", (_where, from, to, path) => {
    expect(issuesOf(VALID.replace(from, to))).toContainEqual({ path, message: "unknown key" });
  });
});

describe("versions", () => {
  test("a newer version is refused, before the rest is looked at", () => {
    const text = "format: drone-sim/aircraft\nversion: 2\nsomething_new: true\n";
    expect(issuesOf(text)).toEqual([
      { path: "version", message: expect.stringContaining("only knows up to 1") },
    ]);
  });

  test("an older version without a migration is refused", () => {
    expect(issuesOf(VALID.replace("version: 1", "version: 0"))).toEqual([
      { path: "version", message: "no migration from version 0" },
    ]);
  });

  test("migrations run in order and do not modify their input", () => {
    const seen: number[] = [];
    const chain: Migration[] = [2, 1].map((from) => ({
      from,
      migrate(doc) {
        seen.push(from);
        doc.touched = from;
        return doc;
      },
    }));
    const input = { format: "drone-sim/aircraft", version: 1 };
    expect(migrateDocument(input, chain, 3)).toEqual({
      format: "drone-sim/aircraft",
      version: 3,
      touched: 2,
    });
    expect(seen).toEqual([1, 2]);
    expect(input).toEqual({ format: "drone-sim/aircraft", version: 1 });
  });
});
