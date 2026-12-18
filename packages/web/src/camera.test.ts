import { describe, expect, test } from "vitest";
import {
  CAMERA_VIEWS,
  cameraGoal,
  follow,
  MIN_CAMERA_HEIGHT_M,
  nextView,
  PILOT_EYE,
} from "./camera.js";

describe("cameraGoal", () => {
  test("chase, facing north: behind is south (+z), above, looking a little ahead", () => {
    // Hand calculation: size 0.35 m → distance max(2.5, 2.45) = 2.5 m, height 1 + 0.875 m.
    const { position, target } = cameraGoal("chase", [0, 1, 0], [1, 0], 0.35);
    expect(position[0]).toBeCloseTo(0, 12);
    expect(position[1]).toBeCloseTo(1.875, 12);
    expect(position[2]).toBeCloseTo(2.5, 12);
    expect(target[2]).toBeCloseTo(-0.7, 12);
    expect(target[1]).toBeCloseTo(1.175, 12);
  });

  test("chase, facing east: behind is west (−x)", () => {
    const { position } = cameraGoal("chase", [10, 2, -5], [0, 1], 0.5);
    // distance max(2.5, 3.5) = 3.5 m
    expect(position[0]).toBeCloseTo(6.5, 12);
    expect(position[2]).toBeCloseTo(-5, 12);
  });

  test("the camera stays above the ground", () => {
    expect(cameraGoal("chase", [0, -2, 0], [1, 0], 0.35).position[1]).toBe(MIN_CAMERA_HEIGHT_M);
  });

  test("pilot stands still and looks; top is above with north up", () => {
    expect(cameraGoal("pilot", [3, 4, 5], [1, 0], 0.35)).toEqual({
      position: [...PILOT_EYE],
      target: [3, 4, 5],
    });
    expect(cameraGoal("top", [3, 4, 5], [0, 1], 0.35).position).toEqual([3, 29, 11]);
  });
});

describe("views and smoothing", () => {
  test("nextView cycles through all views", () => {
    let v = CAMERA_VIEWS[0] ?? "chase";
    const seen = [v];
    for (let i = 0; i < CAMERA_VIEWS.length; i++) {
      v = nextView(v);
      seen.push(v);
    }
    expect(seen).toEqual([...CAMERA_VIEWS, CAMERA_VIEWS[0]]);
  });

  test("follow: 1 − e^−1 of the way after one time constant, whatever the steps", () => {
    const one = follow([0, 0, 0], [10, 0, 0], 0.5, 0.5);
    expect(one[0]).toBeCloseTo(10 * (1 - Math.exp(-1)), 12);
    let p: [number, number, number] = [0, 0, 0];
    for (let i = 0; i < 50; i++) p = follow(p, [10, 0, 0], 0.01, 0.5);
    expect(p[0]).toBeCloseTo(one[0], 9);
    expect(follow([0, 0, 0], [1, 2, 3], 0.1, 0)).toEqual([1, 2, 3]);
  });
});
