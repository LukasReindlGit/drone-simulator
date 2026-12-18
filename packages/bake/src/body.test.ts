import type { Vec3 } from "@drone-sim/design";
import { describe, expect, test } from "vitest";
import {
  AIR_KINEMATIC_VISCOSITY,
  bodyAxialForce0,
  bodyForce,
  bodyNormalForce,
  finiteCylinderEta,
  fuselageFormFactor,
  turbulentSkinFriction,
} from "./body.js";
import type { AeroBody, AeroReference } from "./geometry.js";
import { velocityDirection } from "./strips.js";

const DEG = Math.PI / 180;
/** The example's body: 0.45 m long, 0.12 m across, l/d = 3.75. */
const body: AeroBody = { noseBody: [0, 0, 0], tailBody: [-0.45, 0, 0], diameterM: 0.12 };
const ref: AeroReference = { pointBody: [-0.2, 0, 0], areaM2: 0.1, chordM: 0.1, spanM: 0.5 };

describe("inputs", () => {
  test("air: ν = 1.7894e-5 / 1.225 = 1.46073e-5 m²/s", () => {
    expect(AIR_KINEMATIC_VISCOSITY).toBeCloseTo(1.46073e-5, 9);
  });

  test("η by l/d, interpolated: 3.75 is 0.68 + 0.06 · 1.75 / 3 = 0.715", () => {
    expect(finiteCylinderEta(3.75)).toBeCloseTo(0.715, 12);
    expect(finiteCylinderEta(0.5)).toBe(0.63);
    expect(finiteCylinderEta(10)).toBe(0.82);
    expect(finiteCylinderEta(100)).toBe(0.98);
  });

  test("Raymer: C_f(1e6) = 0.455 / 6^2.58 = 0.0044708; FF(4) = 1 + 60/64 + 4/400 = 1.9475", () => {
    expect(turbulentSkinFriction(1e6)).toBeCloseTo(0.0044708, 7);
    expect(fuselageFormFactor(4)).toBeCloseTo(1.9475, 12);
  });

  test("axial force at 10 m/s: Re 308064, C_f 0.0056259, FF 2.147153, S_wet 0.169646", () => {
    // C_A0 = 0.0056259 · 2.147153 · 0.169646 / 0.1 = 0.0204927.
    expect(bodyAxialForce0(body, 0.1, 10)).toBeCloseTo(0.0204927, 6);
  });

  test("Allen-Perkins at 30°: S_b = 0.0113097, potential 0.113097 · sin 60° · cos 15°", () => {
    // Potential 0.113097 · 0.866025 · 0.965926 = 0.0946078;
    // crossflow 0.715 · 1.2 · 0.054 · sin² 30° / 0.1 = 0.11583.
    const n = bodyNormalForce(body, 0.1, 30 * DEG);
    expect(n.potential).toBeCloseTo(0.0946078, 6);
    expect(n.crossflow).toBeCloseTo(0.11583, 9);
    expect(bodyNormalForce(body, 0.1, 0)).toEqual({ potential: 0, crossflow: 0 });
    // At 90° only the crossflow term: sin 180° = 0.
    expect(bodyNormalForce(body, 0.1, 90 * DEG).potential).toBeCloseTo(0, 12);
  });
});

describe("bodyForce", () => {
  const ca0 = bodyAxialForce0(body, 0.1, 10);
  const close = (a: Vec3, b: Vec3) => {
    for (let i = 0; i < 3; i++) expect(a[i]).toBeCloseTo(b[i] as number, 6);
  };

  test("nose first at α = 30°: up, potential at the nose, crossflow at mid-length", () => {
    const f = bodyForce(body, ref, velocityDirection(30 * DEG, 0), 10);
    // Axial -C_A0 · cos² 30°; normal (0.0946078 + 0.11583) up (-z).
    close(f.force, [-0.75 * ca0, 0, -0.2104378]);
    // M_y = 0.2 · 0.0946078 - 0.025 · 0.11583 = 0.0160258 (nose up: the body destabilises).
    close(f.moment, [0, 0.0160258, 0]);
  });

  test("tail first at α = 150°: the same forces from the tail end", () => {
    const f = bodyForce(body, ref, velocityDirection(150 * DEG, 0), 10);
    close(f.force, [0.75 * ca0, 0, -0.2104378]);
    // M_y = -0.25 · 0.0946078 - 0.025 · 0.11583 = -0.0265477.
    close(f.moment, [0, -0.0265477, 0]);
  });

  test("sideslip is the same as angle of attack, turned about the axis", () => {
    const a = bodyForce(body, ref, velocityDirection(30 * DEG, 0), 10);
    const b = bodyForce(body, ref, velocityDirection(0, 30 * DEG), 10);
    close(b.force, [a.force[0], a.force[2], 0]);
    // Normal force towards -y. M_z = 0.2 · -0.0946078 + 0.025 · 0.11583 = -0.0160258: the nose
    // yaws away from the wind (β > 0 is wind from the right), the mirror image of the pitch case.
    close(b.moment, [0, 0, -a.moment[1]]);
  });

  test("head-on: drag only", () => {
    const f = bodyForce(body, ref, [1, 0, 0], 10);
    close(f.force, [-ca0, 0, 0]);
    close(f.moment, [0, 0, 0]);
  });
});
