import { describe, expect, test } from "vitest";
import {
  maxLiftCoefficient,
  neutralPointX,
  smallestStaticMargin,
  stallSpeedMps,
} from "./aero-analysis.js";
import { type TableFn as Fn, linearLift as lift, tablesOf } from "./test-tables.js";

describe("maxLiftCoefficient and stallSpeedMps", () => {
  test("C_L,max is the largest lift from 0 to 90°, per airspeed", () => {
    const t = tablesOf(
      lift((v) => (v === 20 ? 0.2 : 0)),
      () => 0,
    );
    expect(maxLiftCoefficient(t, 0)).toBeCloseTo(0.8, 12);
    expect(maxLiftCoefficient(t, 1)).toBeCloseTo(1.0, 12);
  });

  test("V_s = √(2W/(ρ S C_L,max)): 10 N, ρ 1.25, S 0.1 m², C_L,max 0.8 → √200 m/s", () => {
    const t = tablesOf(lift(), () => 0);
    // 2·10 / (1.25 · 0.1 · 0.8) = 200
    expect(stallSpeedMps(t, 10, 1.25)).toBeCloseTo(Math.sqrt(200), 9);
  });

  test("C_L,max changing with the airspeed: V_s solves V² · ρ S C_L,max(V) / 2 = W", () => {
    // C_L,max 0.8 at 10 m/s, 1.0 at 20 m/s: linear between, C_L,max(V) = 0.6 + 0.02·V.
    const t = tablesOf(
      lift((v) => (v === 20 ? 0.2 : 0)),
      () => 0,
    );
    const v = stallSpeedMps(t, 10, 1.25);
    // By hand: V²·(0.6 + 0.02·V) = 160 gives V = 13.55 m/s (13.55² · 0.871 = 159.9).
    expect(v).toBeCloseTo(13.55, 2);
    expect(v * v * (0.6 + 0.02 * v)).toBeCloseTo(160, 6);
  });

  test("tables without positive lift throw", () => {
    expect(() =>
      stallSpeedMps(
        tablesOf(
          () => 0,
          () => 0,
        ),
        10,
        1.25,
      ),
    ).toThrow(/no positive lift/);
  });
});

describe("neutralPointX and smallestStaticMargin", () => {
  // C_L = 0.08·α; C_m about the reference point 0.004·α at 10 m/s and 0.002·α at 20 m/s.
  const cm: Fn = (a, v) => (v === 10 ? 0.004 : 0.002) * a;

  test("x_np = x_ref + c̄·(dC_m/dα)/(dC_L/dα)", () => {
    const t = tablesOf(lift(), cm);
    // 10 m/s: -0.2 + 0.1 · 0.004 / 0.08 = -0.195; 20 m/s: -0.2 + 0.1 · 0.002 / 0.08 = -0.1975
    expect(neutralPointX(t, 0)).toBeCloseTo(-0.195, 12);
    expect(neutralPointX(t, 1)).toBeCloseTo(-0.1975, 12);
  });

  test("the margin is taken at the airspeeds from the stall speed up", () => {
    const t = tablesOf(lift(), cm);
    // W 10 N: V_s = √200 = 14.1 m/s, so only 20 m/s counts. (-0.21 + 0.1975) / 0.1 = -0.125
    const sm = smallestStaticMargin(t, -0.21, 10, 1.25);
    expect(sm.airspeedMps).toBe(20);
    expect(sm.neutralPointX).toBeCloseTo(-0.1975, 12);
    expect(sm.margin).toBeCloseTo(-0.125, 12);
  });

  test("below every baked airspeed's stall all count, and the smallest margin wins", () => {
    const t = tablesOf(lift(), cm);
    // W 2 N: V_s = √40 = 6.3 m/s. At 10 m/s (-0.21 + 0.195) / 0.1 = -0.15, at 20 m/s -0.125.
    const sm = smallestStaticMargin(t, -0.21, 2, 1.25);
    expect(sm.airspeedMps).toBe(10);
    expect(sm.margin).toBeCloseTo(-0.15, 12);
  });

  test("stalling above every baked airspeed: the fastest one", () => {
    const t = tablesOf(lift(), cm);
    // W 100 N: V_s = √2000 = 44.7 m/s.
    const sm = smallestStaticMargin(t, -0.19, 100, 1.25);
    expect(sm.airspeedMps).toBe(20);
    // (-0.19 + 0.1975) / 0.1 = 0.075: ahead of the neutral point, stable
    expect(sm.margin).toBeCloseTo(0.075, 12);
  });
});
