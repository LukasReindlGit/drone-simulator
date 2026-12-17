import { AircraftFileError } from "@drone-sim/aircraft";
import { describe, expect, test } from "vitest";
import { rotorCurves, torqueConstantNmPerA } from "./propulsion.js";
import type { Curve } from "./sim-model.js";

/** The value of a curve at x, by linear interpolation (enough for the tests' points). */
function at(curve: Curve, x: number): number {
  for (let i = 1; i < curve.length; i++) {
    const lo = curve[i - 1] as readonly [number, number];
    const hi = curve[i] as readonly [number, number];
    if (x <= hi[0]) return lo[1] + ((hi[1] - lo[1]) * (x - lo[0])) / (hi[0] - lo[0]);
  }
  return Number.NaN;
}

const part = (points: [number, number, number][]) => ({
  kind: "propulsion" as const,
  mass_kg: 0.033,
  kv_rpm_per_v: 2450,
  prop_diameter_m: 0.127,
  test: { cells: 4, points },
});

test("torque constant from Kv: 1 / (2450 · 2π/60) = 1 / 256.563 = 0.00389767 N·m/A", () => {
  expect(torqueConstantNmPerA(2450)).toBeCloseTo(0.00389767, 8);
});

describe("rotorCurves", () => {
  test("a single test point: ArduPilot's thrust shape through it, torque from Kt·I", () => {
    const c = rotorCurves(part([[1, 13.4547, 43.54]]), "parts.motor");
    // T(1) = 13.4547 N; T(0.5) = 13.4547 · (0.35 · 0.5 + 0.65 · 0.25) = 13.4547 · 0.3375 = 4.54096.
    expect(at(c.thrustCurveN, 1)).toBeCloseTo(13.4547, 10);
    expect(at(c.thrustCurveN, 0.5)).toBeCloseTo(4.540961, 6);
    expect(at(c.thrustCurveN, 0)).toBe(0);
    // Q(1) = Kt · I = 0.00389767 · 43.54 = 0.169705 N·m; Q(0.5) = Q(1) · 0.3375 = 0.057275.
    expect(at(c.torqueCurveNm, 1)).toBeCloseTo(0.169705, 6);
    expect(at(c.torqueCurveNm, 0.5)).toBeCloseTo(0.057275, 6);
    // I(0.5) = 43.54 · 0.3375^1.5 = 43.54 · 0.1960698 = 8.53688 A.
    expect(at(c.currentCurveA, 1)).toBeCloseTo(43.54, 10);
    expect(at(c.currentCurveA, 0.5)).toBeCloseTo(8.53688, 5);
    expect(c.thrustCurveN).toHaveLength(21);
  });

  test("a single point below full throttle: the curve passes through it", () => {
    const c = rotorCurves(part([[0.8, 10, 30]]), "parts.motor");
    expect(at(c.thrustCurveN, 0.8)).toBeCloseTo(10, 10);
    expect(at(c.currentCurveA, 0.8)).toBeCloseTo(30, 10);
    // T(1)/T(0.8) = 1 / (0.35 · 0.8 + 0.65 · 0.64) = 1 / 0.696: 14.3678 N.
    expect(at(c.thrustCurveN, 1)).toBeCloseTo(14.3678, 4);
  });

  test("several points: the measured values, from (0, 0)", () => {
    const c = rotorCurves(
      part([
        [0.5, 1, 3],
        [1, 10, 40],
      ]),
      "parts.motor",
    );
    expect(c.thrustCurveN).toEqual([
      [0, 0],
      [0.5, 1],
      [1, 10],
    ]);
    expect(c.currentCurveA).toEqual([
      [0, 0],
      [0.5, 3],
      [1, 40],
    ]);
    // k = Kt · 40 A / 10 N = 0.0155907 m: Q(0.5) = 0.0155907 N·m, Q(1) = 0.155907 N·m.
    expect(at(c.torqueCurveNm, 0.5)).toBeCloseTo(0.0155907, 7);
    expect(at(c.torqueCurveNm, 1)).toBeCloseTo(0.155907, 6);
  });

  test("a test that starts at command 0 is not given a second zero point", () => {
    const c = rotorCurves(
      part([
        [0, 0, 0.5],
        [1, 10, 40],
      ]),
      "parts.motor",
    );
    expect(c.currentCurveA).toEqual([
      [0, 0.5],
      [1, 40],
    ]);
  });

  test.each([
    [[[0, 5, 1]] as [number, number, number][]],
    [
      [
        [0.5, 1, 1],
        [1, 0, 2],
      ] as [number, number, number][],
    ],
  ])("rejects a highest test point without throttle or thrust: %j", (points) => {
    expect(() => rotorCurves(part(points), "parts.motor")).toThrow(AircraftFileError);
    expect(() => rotorCurves(part(points), "parts.motor")).toThrow("parts.motor.test.points");
  });
});
