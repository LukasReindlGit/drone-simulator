import { describe, expect, test } from "vitest";
import { fullRangeSection, type PolarPoint, viterna, viternaCdMax } from "./poststall.js";

const deg = Math.PI / 180;

/** A symmetric section, stalling at ±15° with C_L = ±1.0, C_D = 0.05. */
const polar: PolarPoint[] = [
  { alphaRad: -15 * deg, cl: -1.0, cd: 0.05 },
  { alphaRad: 0, cl: 0, cd: 0.01 },
  { alphaRad: 15 * deg, cl: 1.0, cd: 0.05 },
];
const stall = polar[2] as PolarPoint;

describe("viterna", () => {
  test("C_D,max = 1.11 + 0.018·AR, capped at AR 50", () => {
    expect(viternaCdMax(5)).toBeCloseTo(1.2, 12);
    expect(viternaCdMax(80)).toBeCloseTo(2.01, 12);
  });

  test("at 45° by hand", () => {
    // sin 15° = 0.258819, cos 15° = 0.965926, C_D,max = 1.2 (AR 5).
    // B2 = (0.05 - 1.2 · 0.0669873) / 0.965926 = -0.0314566
    // A2 = (1.0 - 1.2 · 0.25) · 0.258819 / 0.933013 = 0.194181
    // C_L = 0.6 · sin 90° + 0.194181 · 0.5 / 0.707107 = 0.737306
    // C_D = 1.2 · 0.5 - 0.0314566 · 0.707107 = 0.577757
    const c = viterna(45 * deg, stall, 1.2);
    expect(c.cl).toBeCloseTo(0.737306, 5);
    expect(c.cd).toBeCloseTo(0.577757, 5);
  });

  test("continuous at the stall point, flat-plate values at 90°", () => {
    const atStall = viterna(stall.alphaRad, stall, 1.2);
    expect(atStall.cl).toBeCloseTo(1.0, 12);
    expect(atStall.cd).toBeCloseTo(0.05, 12);
    const at90 = viterna(90 * deg, stall, 1.2);
    expect(at90.cl).toBeCloseTo(0, 12);
    expect(at90.cd).toBeCloseTo(1.2, 12);
  });
});

describe("fullRangeSection", () => {
  const section = fullRangeSection(polar, 5);

  test("interpolates inside the polar", () => {
    const c = section(7.5 * deg);
    expect(c.cl).toBeCloseTo(0.5, 12);
    expect(c.cd).toBeCloseTo(0.03, 12);
  });

  test("odd lift and even drag for a symmetric polar, all the way round", () => {
    for (let a = -180; a <= 180; a += 5) {
      const plus = section(a * deg);
      const minus = section(-a * deg);
      expect(plus.cl).toBeCloseTo(-minus.cl, 12);
      expect(plus.cd).toBeCloseTo(minus.cd, 12);
      expect(plus.cd).toBeGreaterThan(0);
    }
  });

  test("trailing edge first: the mirror of the forward flow", () => {
    // C_L(180° - 45°) = -C_L(45°), C_D the same.
    const c = section(135 * deg);
    expect(c.cl).toBeCloseTo(-0.737306, 5);
    expect(c.cd).toBeCloseTo(0.577757, 5);
    // Flow straight from behind: the zero-lift drag of the forward polar.
    expect(section(180 * deg).cl).toBeCloseTo(0, 12);
    expect(section(180 * deg).cd).toBeCloseTo(0.01, 12);
    // Wraps: 190° is -170°.
    expect(section(190 * deg).cl).toBeCloseTo(section(-170 * deg).cl, 12);
  });

  test("continuous across ±90°", () => {
    const below = section(89.999 * deg);
    const above = section(90.001 * deg);
    expect(above.cl).toBeCloseTo(below.cl, 3);
    expect(above.cd).toBeCloseTo(below.cd, 6);
  });

  test("rejects polars that do not span 0 or reach ±90°", () => {
    expect(() => fullRangeSection([{ alphaRad: 0.1, cl: 1, cd: 0.1 }, stall], 5)).toThrow();
    expect(() => fullRangeSection([polar[0] as PolarPoint], 5)).toThrow();
    expect(() =>
      fullRangeSection([polar[0] as PolarPoint, { alphaRad: 1.6, cl: 0, cd: 1 }], 5),
    ).toThrow();
  });
});
