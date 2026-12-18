import type { Vec3 } from "@drone-sim/design";
import { describe, expect, test } from "vitest";
import { type AeroPanel, type AeroReference, PLACEHOLDER_AIRFOIL } from "./geometry.js";
import {
  interferenceFactor,
  liftSlopeRatio,
  linearSection,
  normalForceRatio,
  type PanelSection,
  panelAspectRatio,
  panelForce,
  panelFrame,
  panelPolar,
  perpendicular,
  pressureCentre,
  THIN_AIRFOIL,
  velocityDirection,
  windForces,
} from "./strips.js";

const DEG = Math.PI / 180;
const close = (a: Vec3, b: Vec3, digits = 9) => {
  for (let i = 0; i < 3; i++) expect(a[i]).toBeCloseTo(b[i] as number, digits);
};

/** A flat rectangular right wing: chord 0.1, span 0.3, leading edge on the y axis. */
const right: AeroPanel = {
  id: "r",
  component: "main",
  rootLeadingEdge: [0, 0, 0],
  rootChordM: 0.1,
  tipLeadingEdge: [0, 0.3, 0],
  tipChordM: 0.1,
  airfoil: PLACEHOLDER_AIRFOIL,
};
const ref: AeroReference = { pointBody: [-0.025, 0, 0], areaM2: 0.03, chordM: 0.1, spanM: 0.6 };
/** A section with c_l = 1, c_d = 0.1 at every angle, stall at 10°. */
const constant: PanelSection = {
  section: () => ({ cl: 1, cd: 0.1 }),
  stallPosRad: 10 * DEG,
  stallNegRad: 10 * DEG,
};

describe("frames", () => {
  test("velocity direction (Stevens and Lewis 2.3-6)", () => {
    close(velocityDirection(0, 0), [1, 0, 0]);
    close(velocityDirection(30 * DEG, 0), [Math.sqrt(3) / 2, 0, 0.5]);
    close(velocityDirection(0, 30 * DEG), [Math.sqrt(3) / 2, 0.5, 0]);
  });

  test("panel normals: up for a flat right wing, down for a flat left one, 45° for an X panel", () => {
    close(panelFrame(right).n, [0, 0, -1]);
    close(panelFrame({ ...right, tipLeadingEdge: [0, -0.3, 0] }).n, [0, 0, 1]);
    // A panel going right and down at 45°: s = (0, √½, √½), n = s × x = (0, √½, -√½).
    const x = panelFrame({ ...right, tipLeadingEdge: [-0.1, 0.2, 0.2] });
    close(x.s, [0, Math.SQRT1_2, Math.SQRT1_2]);
    close(x.n, [0, Math.SQRT1_2, -Math.SQRT1_2]);
  });
});

describe("panelForce", () => {
  test("flat wing head-on: lift along n, drag along t, at the quarter chord", () => {
    // ΔC_F summed: 1 · 0.1 · 0.3 / 0.03 = 1 times (c_l · n + c_d · t) = (-0.1, 0, -1).
    const f = panelForce(right, constant, velocityDirection(0, 0), ref);
    close(f.force, [-0.1, 0, -1]);
    // Quarter chord x = -0.025 = the reference x; mean arm y = 0.15:
    // M = r × F = (0.15 · -1, 0, -0.15 · -0.1) = (-0.15, 0, 0.015).
    close(f.moment, [-0.15, 0, 0.015]);
  });

  test("angle of attack: the section sees α, lift turns with the flow", () => {
    const seen: number[] = [];
    const s: PanelSection = {
      ...constant,
      section: (a) => {
        seen.push(a);
        return { cl: 1, cd: 0 };
      },
    };
    const f = panelForce(right, s, velocityDirection(6 * DEG, 0), ref);
    expect(seen[0]).toBeCloseTo(6 * DEG, 12);
    // e_L = -sin α · t + cos α · n = (sin 6°, 0, -cos 6°).
    close(f.force, [Math.sin(6 * DEG), 0, -Math.cos(6 * DEG)]);
  });

  test("sideslip on a flat wing: the spanwise part is dropped (independence principle)", () => {
    // β = 30°: in-plane speed² = cos² 30° = 0.75, α_s = 0.
    const f = panelForce(right, constant, velocityDirection(0, 30 * DEG), ref);
    close(f.force, [-0.075, 0, -0.75]);
  });

  test("angle factor turns the flow seen by the section", () => {
    const seen: number[] = [];
    const s: PanelSection = {
      ...constant,
      section: (a) => {
        seen.push(a);
        return { cl: 0, cd: 0 };
      },
    };
    panelForce(right, s, velocityDirection(8 * DEG, 0), ref, 0.25);
    expect(seen[0]).toBeCloseTo(2 * DEG, 12);
  });

  test("no in-plane flow, no force", () => {
    const f = panelForce(right, constant, [0, 1, 0], ref);
    close(f.force, [0, 0, 0]);
  });
});

test("pressure centre: c/4 attached, c/2 at 90°, mirrored beyond", () => {
  const s = 10 * DEG;
  expect(pressureCentre(5 * DEG, s, s)).toBe(0.25);
  expect(pressureCentre(10 * DEG, s, s)).toBe(0.25);
  // Halfway from 10° to 90°: 0.25 + 0.125.
  expect(pressureCentre(50 * DEG, s, s)).toBeCloseTo(0.375, 12);
  expect(pressureCentre(-50 * DEG, s, 20 * DEG)).toBeCloseTo(0.25 + (0.25 * 30) / 70, 12);
  expect(pressureCentre(90 * DEG, s, s)).toBeCloseTo(0.5, 12);
  expect(pressureCentre(130 * DEG, s, s)).toBeCloseTo(1 - 0.375, 12);
  expect(pressureCentre(180 * DEG, s, s)).toBeCloseTo(0.75, 12);
});

describe("lifting line", () => {
  test("k = 1 leaves the polar as it is", () => {
    const p = [{ alphaRad: 0.1, cl: 0.6, cd: 0.02 }];
    expect(panelPolar(p, 1)[0]).toEqual(p[0]);
  });

  test("k = 0.5: induced angle c_l·(1/k - 1)/(2π), force tilted back by it", () => {
    // α_i = 1 · 1 / (2π) = 0.159155; α = 0.1 + 0.159155 = 0.259155;
    // c_L = cos α_i - 0.1 sin α_i = 0.987362 - 0.015849 = 0.971513;
    // c_D = 0.1 cos α_i + sin α_i = 0.098736 + 0.158484 = 0.257220.
    const [p] = panelPolar([{ alphaRad: 0.1, cl: 1, cd: 0.1 }], 0.5);
    expect(p?.alphaRad).toBeCloseTo(0.259155, 6);
    expect(p?.cl).toBeCloseTo(0.971513, 6);
    expect(p?.cd).toBeCloseTo(0.25722, 5);
  });

  test("points that would go backwards are dropped", () => {
    // k = 0.5, α_i = c_l / (2π): 0.1 + 0.159155 = 0.259155; 0.11 + 0.031831 = 0.141831 (behind,
    // dropped); 0.3 + 0.175070 = 0.475070.
    const out = panelPolar(
      [
        { alphaRad: 0.1, cl: 1, cd: 0 },
        { alphaRad: 0.11, cl: 0.2, cd: 0 },
        { alphaRad: 0.3, cl: 1.1, cd: 0 },
      ],
      0.5,
    );
    expect(out).toHaveLength(2);
    expect(out[0]?.alphaRad).toBeCloseTo(0.259155, 6);
    expect(out[1]?.alphaRad).toBeCloseTo(0.47507, 5);
  });

  test("slope ratio: AVL force over the strip model's thin-airfoil force", () => {
    // Thin airfoil on the flat wing at α: normal force 2π·α·1 (area ratio 1) along n.
    const v = velocityDirection(2 * DEG, 0);
    const strip = panelForce(right, THIN_AIRFOIL, v, ref).force;
    expect(-strip[2]).toBeCloseTo(2 * Math.PI * 2 * DEG * Math.cos(2 * DEG), 9);
    const k = liftSlopeRatio(right, ref, [
      { velocity: v, avlForce: [strip[0] * 0.6, 0, strip[2] * 0.6] },
    ]);
    expect(k).toBeCloseTo(0.6, 12);
    expect(normalForceRatio(right, [{ a: [0, 0, -3], b: [0, 0, -4] }])).toBeCloseTo(0.75, 12);
  });

  test("linear section: c_l = k·2π·α", () => {
    expect(linearSection(0.5).section(0.1).cl).toBeCloseTo(0.1 * Math.PI, 12);
    // Beyond 90°, mirrored: at 170° it is -c_l(10°) = -0.5 · 2π · 10° = -0.548311.
    expect(linearSection(0.5).section(170 * DEG).cl).toBeCloseTo(-0.548311, 6);
    expect(linearSection(0.5).section(-170 * DEG).cl).toBeCloseTo(0.548311, 6);
  });

  test("aspect ratio of a panel as half a wing: 2·b²/S", () => {
    // b = 0.3, S = 0.03: 2 · 0.09 / 0.03 = 6.
    expect(panelAspectRatio(right)).toBeCloseTo(6, 12);
  });
});

test("interference factor 1 - (1 - f)·g, g clamped to 0..1", () => {
  expect(interferenceFactor(0.25, 1)).toBe(0.25);
  expect(interferenceFactor(0.25, 0.5)).toBe(0.625);
  expect(interferenceFactor(0.25, 0)).toBe(1);
  expect(interferenceFactor(0.25, 3)).toBe(0.25);
});

describe("wind axes", () => {
  test("a pure drag force gives C_D only, at any α and β", () => {
    const v = velocityDirection(25 * DEG, -15 * DEG);
    const w = windForces([-0.3 * v[0], -0.3 * v[1], -0.3 * v[2]], 25 * DEG, -15 * DEG);
    expect(w.CD).toBeCloseTo(0.3, 12);
    expect(w.CL).toBeCloseTo(0, 12);
    expect(w.CY).toBeCloseTo(0, 12);
  });

  test("lift is perpendicular to the velocity in the x-z plane, upwards", () => {
    const a = 20 * DEG;
    const w = windForces([0.5 * Math.sin(a), 0, -0.5 * Math.cos(a)], a, 0);
    expect(w.CL).toBeCloseTo(0.5, 12);
    expect(w.CD).toBeCloseTo(0, 12);
  });

  test("side force along body y at α = β = 0", () => {
    expect(windForces([0, 0.2, 0], 0, 0).CY).toBeCloseTo(0.2, 12);
  });

  test("perpendicular part", () => {
    close(perpendicular([1, 2, 0], [1, 0, 0]), [0, 2, 0]);
  });
});
