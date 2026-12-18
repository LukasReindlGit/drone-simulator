import { readFileSync } from "node:fs";
import { loadAircraft } from "@drone-sim/design";
import { describe, expect, test } from "vitest";
import {
  type AeroPanel,
  aeroGeometry,
  PLACEHOLDER_AIRFOIL,
  panelAreaM2,
  panelMac,
  panelSpanM,
} from "./geometry.js";

const example = loadAircraft(
  readFileSync(
    new URL("../../../examples/x-tail-tailsitter/aircraft.yaml", import.meta.url),
    "utf8",
  ),
);

/** A trapezoid: root chord 0.2, tip chord 0.1, span 0.5 at 45° dihedral. */
const panel: AeroPanel = {
  id: "p",
  component: "main",
  rootLeadingEdge: [0, 0, 0],
  rootChordM: 0.2,
  tipLeadingEdge: [-0.1, 0.5 * Math.SQRT1_2, -0.5 * Math.SQRT1_2],
  tipChordM: 0.1,
  airfoil: PLACEHOLDER_AIRFOIL,
};

describe("panel", () => {
  test("span, area and mean aerodynamic chord of a trapezoid", () => {
    // Span perpendicular to x: hypot(0.3536, 0.3536) = 0.5. Area 0.5 · (0.2 + 0.1) / 2 = 0.075.
    expect(panelSpanM(panel)).toBeCloseTo(0.5, 12);
    expect(panelAreaM2(panel)).toBeCloseTo(0.075, 12);
    // λ = 0.5: c̄ = 2/3 · 0.2 · 1.75 / 1.5 = 0.15556, η = 2 / 4.5 = 0.44444,
    // leading edge x = -0.1 · 0.44444 = -0.044444.
    const mac = panelMac(panel);
    expect(mac.chordM).toBeCloseTo(0.155556, 6);
    expect(mac.leadingEdge[0]).toBeCloseTo(-0.044444, 6);
    expect(mac.leadingEdge[1]).toBeCloseTo(0.44444 * 0.5 * Math.SQRT1_2, 5);
  });
});

describe("aeroGeometry of the x-tail example", () => {
  const g = aeroGeometry(example.skeleton);

  test("four main panels and four tail panels, with their chords", () => {
    expect(g.panels.map((p) => `${p.component}:${p.id}`)).toEqual([
      "main:wing_1",
      "main:wing_2",
      "main:wing_3",
      "main:wing_4",
      "tail:tail_1",
      "tail:tail_2",
      "tail:tail_3",
      "tail:tail_4",
    ]);
    for (const p of g.panels.slice(0, 4)) {
      expect(p.rootChordM).toBeCloseTo(0.12, 12);
      expect(p.tipChordM).toBeCloseTo(0.07, 12);
      // From the body surface (r = 0.06) to the tip (r = 0.25).
      expect(panelSpanM(p)).toBeCloseTo(0.19, 12);
    }
    for (const p of g.panels.slice(4)) {
      expect(p.rootChordM).toBeCloseTo(0.06, 12);
      expect(panelSpanM(p)).toBeCloseTo(0.07, 12);
    }
  });

  test("reference values by hand", () => {
    // Area 4 · 0.19 · (0.12 + 0.07) / 2 = 0.0722. λ = 0.58333: c̄ = 0.097195 at η = 0.45614.
    // Root LE x = -(0.5 · 0.45 - 0.06) = -0.165; tip LE x = -0.165 - 0.19 · tan 20° = -0.234154;
    // MAC LE x = -0.165 - 0.45614 · 0.069154 = -0.196544; quarter point -0.196544 - 0.024299.
    expect(g.reference.areaM2).toBeCloseTo(0.0722, 12);
    expect(g.reference.chordM).toBeCloseTo(0.097195, 5);
    expect(g.reference.spanM).toBeCloseTo(0.5, 12);
    expect(g.reference.pointBody[0]).toBeCloseTo(-0.220843, 5);
    expect(g.reference.pointBody[1]).toBe(0);
    expect(g.reference.pointBody[2]).toBe(0);
  });

  test("the fuselage becomes the body: 0.45 m from the nose datum, 0.12 m across", () => {
    expect(g.body?.noseBody).toEqual([0, 0, 0]);
    expect(g.body?.tailBody[0]).toBeCloseTo(-0.45, 12);
    expect(g.body?.diameterM).toBe(0.12);
  });
});
