import { readFileSync } from "node:fs";
import { describe, expect, test } from "vitest";
import {
  avlBodyForce,
  avlGeometryFile,
  avlScript,
  carryThroughName,
  carryThroughRoot,
  parseAvlSurfaceForces,
} from "./avl.js";
import { type AeroGeometry, type AeroPanel, PLACEHOLDER_AIRFOIL } from "./geometry.js";

const fixture = (name: string) =>
  readFileSync(new URL(`../fixtures/${name}`, import.meta.url), "utf8");

/** The value after `name =` in AVL's FT output. */
const total = (text: string, name: string) =>
  Number(new RegExp(`${name}\\s*=\\s*(-?[\\d.]+)`).exec(text)?.[1]);

/** A panel at 45° below the right side, root 0.06 off the axis, swept: chord 0.12 → 0.07. */
const panel: AeroPanel = {
  id: "wing_1",
  component: "main",
  rootLeadingEdge: [-0.1, 0.06 * Math.SQRT1_2, 0.06 * Math.SQRT1_2],
  rootChordM: 0.12,
  tipLeadingEdge: [-0.2, 0.26 * Math.SQRT1_2, 0.26 * Math.SQRT1_2],
  tipChordM: 0.07,
  airfoil: PLACEHOLDER_AIRFOIL,
};
const geometry: AeroGeometry = {
  panels: [panel],
  reference: { pointBody: [-0.15, 0, 0], areaM2: 0.019, chordM: 0.1, spanM: 0.52 },
};

describe("avl geometry", () => {
  test("carry-through to the axis along the leading edge and chord lines", () => {
    // Radius 0.06 → 0.26: going in by 0.06 is -0.3 of the panel. x: -0.1 + 0.3 · 0.1 = -0.07;
    // chord 0.12 + 0.3 · 0.05 = 0.135.
    const c = carryThroughRoot(panel);
    expect(c?.leadingEdge[0]).toBeCloseTo(-0.07, 12);
    expect(c?.leadingEdge[1]).toBe(0);
    expect(c?.leadingEdge[2]).toBe(0);
    expect(c?.chordM).toBeCloseTo(0.135, 12);
    expect(carryThroughRoot({ ...panel, rootLeadingEdge: [0, 0, 0] })).toBeUndefined();
    // Tip no further out than the root: no carry-through (no division by zero).
    expect(
      carryThroughRoot({
        ...panel,
        tipLeadingEdge: [-0.2, 0.06 * Math.SQRT1_2, 0.06 * Math.SQRT1_2],
      }),
    ).toBeUndefined();
  });

  test("file: reference values, panel and carry-through in AVL axes (x aft, z up)", () => {
    const lines = avlGeometryFile(geometry).split("\n");
    expect(lines.slice(1, 5)).toEqual([
      "0.0",
      "0 0 0.0",
      "0.019000 0.100000 0.520000",
      "0.150000 0.000000 0.000000",
    ]);
    const surface = lines.indexOf("wing_1");
    expect(lines[surface - 1]).toBe("SURFACE");
    // Root section: x 0.1, y 0.042426, z -0.042426 (down in FRD is negative z in AVL).
    expect(lines[surface + 5]).toBe("0.100000 0.042426 -0.042426 0.120000 0.0");
    expect(lines[surface + 6]).toBe("NACA");
    expect(lines[surface + 7]).toBe("0012");
    const carry = lines.indexOf(carryThroughName("wing_1"));
    expect(carry).toBeGreaterThan(surface);
    expect(lines[carry + 5]).toBe("0.070000 0.000000 0.000000 0.135000 0.0");
    // The carry-through ends at the panel's root.
    expect(lines[carry + 9]).toBe(lines[surface + 5]);
  });

  test("script: one FN file per case", () => {
    const s = avlScript("a.avl", [
      { alphaDeg: 2, betaDeg: 0 },
      { alphaDeg: 0, betaDeg: 2 },
    ]).split("\n");
    expect(s.slice(0, 7)).toEqual(["LOAD a.avl", "OPER", "A A 2", "B B 0", "X", "FN", "fn0.txt"]);
    expect(s.slice(7, 12)).toEqual(["A A 0", "B B 2", "X", "FN", "fn1.txt"]);
  });
});

describe("avl surface forces (real output)", () => {
  test("a fin in sideslip: CD is -CX, so CL and CD are stability axes and CY is body y", () => {
    const text = fixture("avl-fin-sideslip.txt");
    const f = parseAvlSurfaceForces(text).get("fin");
    expect(f).toEqual({ CL: 0, CD: -0.0452, CY: -0.4231 });
    // α = 0: body force = (-CD, CY, -CL) = AVL's totals.
    const b = avlBodyForce(f as NonNullable<typeof f>, 0);
    expect(b[0]).toBeCloseTo(total(text, "CXtot"), 4);
    expect(b[1]).toBeCloseTo(total(text, "CYtot"), 4);
    expect(b[2]).toBeCloseTo(-0, 4);
  });

  test("a flat wing at α 4°, β 3°: the two surfaces' body forces sum to AVL's CX, CY, CZ", () => {
    // X = -CD cos α + CL sin α = -0.0025 · 0.997564 + 0.1197 · 0.069756 = 0.0058560 per surface.
    const text = fixture("avl-wing-a4-b3.txt");
    const forces = parseAvlSurfaceForces(text);
    expect([...forces.keys()]).toEqual(["right", "left"]);
    const sum = [...forces.values()]
      .map((f) => avlBodyForce(f, 4))
      .reduce((a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]]);
    expect(sum[0]).toBeCloseTo(2 * 0.005856, 6);
    expect(sum[0]).toBeCloseTo(total(text, "CXtot"), 3);
    expect(sum[1]).toBeCloseTo(total(text, "CYtot"), 4);
    expect(sum[2]).toBeCloseTo(total(text, "CZtot"), 3);
  });

  test("no table fails", () => {
    expect(() => parseAvlSurfaceForces("nothing")).toThrow(/no surface force table/);
  });
});
