import { expect, test } from "vitest";
import { checkCurve, interpolate } from "./curve.js";
import { THRUST_CURVE_N } from "./test-models.js";

test("linear interpolation between measured points, by hand", () => {
  // Between (0, 0) and (0.5, 4.1): 0.25 → 2.05. Between (0.5, 4.1) and (1, 9.8): 0.75 → 6.95.
  expect(interpolate(THRUST_CURVE_N, 0.25)).toBeCloseTo(2.05, 12);
  expect(interpolate(THRUST_CURVE_N, 0.75)).toBeCloseTo(6.95, 12);
  expect(interpolate(THRUST_CURVE_N, 0.5)).toBe(4.1);
});

test("the end values hold outside the curve", () => {
  expect(interpolate(THRUST_CURVE_N, -1)).toBe(0);
  expect(interpolate(THRUST_CURVE_N, 2)).toBe(9.8);
});

test("a curve needs two points with strictly ascending x", () => {
  expect(() => checkCurve([[0, 1]], "c")).toThrow(/c: needs at least two points/);
  expect(() =>
    checkCurve(
      [
        [0, 1],
        [0, 2],
      ],
      "c",
    ),
  ).toThrow(/c\[1\]: x must be strictly ascending/);
  expect(() =>
    checkCurve(
      [
        [0, 1],
        [1, Number.NaN],
      ],
      "c",
    ),
  ).toThrow(/c\[1\]: not finite/);
  expect(() => checkCurve(THRUST_CURVE_N, "c")).not.toThrow();
});
