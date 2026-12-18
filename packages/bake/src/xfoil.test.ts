import { readFileSync } from "node:fs";
import { describe, expect, test } from "vitest";
import type { PolarPoint } from "./poststall.js";
import {
  attachedPolar,
  isSymmetricAirfoil,
  mirrorPositiveHalf,
  nacaDigits,
  parseXfoilPolar,
  stallIndex,
  xfoilScript,
} from "./xfoil.js";

const fixture = (name: string) =>
  readFileSync(new URL(`../fixtures/${name}`, import.meta.url), "utf8");
const DEG = Math.PI / 180;

describe("xfoil script", () => {
  test("NACA generator, viscous at the Reynolds number, both sweeps, polar written at the end", () => {
    const s = xfoilScript("NACA 0012", 66000, "polar.txt").split("\n");
    expect(s).toContain("NACA 0012");
    expect(s).toContain("VISC 6.6000e+4");
    expect(s).toContain("ASEQ 0 20 0.5");
    expect(s).toContain("ASEQ 0 -20 -0.5");
    expect(s.indexOf("PWRT")).toBeGreaterThan(s.indexOf("ASEQ 0 -20 -0.5"));
    expect(s[s.indexOf("PWRT") + 1]).toBe("polar.txt");
  });

  test("only NACA 4-digit airfoils", () => {
    expect(nacaDigits("NACA 2412")).toBe("2412");
    expect(() => nacaDigits("e387.dat")).toThrow(/NACA 4-digit/);
  });
});

describe("xfoil polar of NACA 0012 at Re 1e5 (real output)", () => {
  const points = parseXfoilPolar(fixture("xfoil-naca0012-re1e5.txt"));

  test("parsed, sorted, α = 0 once", () => {
    // 41 points up (0..20), 40 down (-0.5..-20) less one that did not converge (-14).
    expect(points).toHaveLength(80);
    expect(points.filter((p) => p.alphaRad === 0)).toHaveLength(1);
    for (let i = 1; i < points.length; i++) {
      expect((points[i] as PolarPoint).alphaRad).toBeGreaterThan(
        (points[i - 1] as PolarPoint).alphaRad,
      );
    }
    const at4 = points.find((p) => Math.abs(p.alphaRad - 4 * DEG) < 1e-9);
    expect(at4).toEqual({ alphaRad: 4 * DEG, cl: 0.5362, cd: 0.01519 });
  });

  test("attached part: from the negative stall (-10°) to the positive stall (10°)", () => {
    // C_L 0.9678 at 10° is higher than at 10.5° (0.9644) and 11° (0.9276); -0.9677 likewise.
    const a = attachedPolar(points);
    expect((a[0] as PolarPoint).alphaRad).toBeCloseTo(-10 * DEG, 12);
    expect((a[a.length - 1] as PolarPoint).alphaRad).toBeCloseTo(10 * DEG, 12);
    expect(a[a.length - 1]?.cl).toBe(0.9678);
    expect(a).toHaveLength(41);
  });
});

describe("xfoil polar of NACA 0012 at Re 4e4 (real output)", () => {
  test("the laminar-bubble wiggle near 0 is not taken for the stall", () => {
    // 0.5° and 1° have C_L below 0 (-0.0142, -0.0176), but far from half the sweep's largest |C_L|.
    const a = attachedPolar(parseXfoilPolar(fixture("xfoil-naca0012-re4e4.txt")));
    const last = a[a.length - 1] as PolarPoint;
    expect(last.alphaRad).toBeCloseTo(8 * DEG, 12);
    expect(last.cl).toBe(0.8195);
  });
});

test("symmetric airfoils: the positive half mirrored", () => {
  expect(isSymmetricAirfoil("NACA 0012")).toBe(true);
  expect(isSymmetricAirfoil("NACA 2412")).toBe(false);
  const m = mirrorPositiveHalf([
    { alphaRad: -0.1, cl: -0.55, cd: 0.03 },
    { alphaRad: 0, cl: 0.001, cd: 0.01 },
    { alphaRad: 0.1, cl: 0.5, cd: 0.02 },
    { alphaRad: 0.2, cl: 0.9, cd: 0.04 },
  ]);
  expect(m).toEqual([
    { alphaRad: -0.2, cl: -0.9, cd: 0.04 },
    { alphaRad: -0.1, cl: -0.5, cd: 0.02 },
    { alphaRad: 0, cl: 0, cd: 0.01 },
    { alphaRad: 0.1, cl: 0.5, cd: 0.02 },
    { alphaRad: 0.2, cl: 0.9, cd: 0.04 },
  ]);
});

describe("stallIndex", () => {
  const sweep = (cls: number[]) => cls.map((cl, i) => ({ alphaRad: i * DEG, cl, cd: 0.01 }));

  test("the first maximum above both followers and above half the largest |C_L|", () => {
    expect(stallIndex(sweep([0, 0.3, 0.6, 0.8, 0.7, 0.75, 0.9]))).toBe(3);
    // 0.1 at index 1 is a maximum, but below half of 0.9.
    expect(stallIndex(sweep([0, 0.1, 0.05, 0.02, 0.5, 0.9, 0.8, 0.7]))).toBe(5);
  });

  test("a sweep without a maximum fails", () => {
    expect(() => stallIndex(sweep([0, 0.1, 0.2, 0.3, 0.4]))).toThrow(/no stall/);
  });
});
