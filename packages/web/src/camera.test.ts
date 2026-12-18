import { describe, expect, test } from "vitest";
import {
  CAMERA_VIEWS,
  cameraGoal,
  chaseTauS,
  follow,
  MIN_CAMERA_HEIGHT_M,
  nextView,
  PILOT_EYE,
} from "./camera.js";

describe("cameraGoal", () => {
  test("chase, facing north: behind is south (+z), above, looking a little ahead", () => {
    // Hand calculation: size 0.35 m → distance max(1.1, 1.575) = 1.575 m, height 1 + 0.39375 m.
    const { position, target } = cameraGoal("chase", [0, 1, 0], [1, 0], 0.35);
    expect(position[0]).toBeCloseTo(0, 12);
    expect(position[1]).toBeCloseTo(1.39375, 12);
    expect(position[2]).toBeCloseTo(1.575, 12);
    expect(target[2]).toBeCloseTo(-0.7, 12);
    expect(target[1]).toBeCloseTo(1.175, 12);
  });

  test("chase at speed: further back by 0.15 s of flight, and the camera lags less (#37)", () => {
    // Facing east at 20 m/s, size 0.5 m: 2.25 m + 0.15·20 = 5.25 m behind.
    const { position } = cameraGoal("chase", [10, 2, -5], [0, 1], 0.5, 20);
    expect(position[0]).toBeCloseTo(10 - 5.25, 12);
    expect(chaseTauS(0)).toBeCloseTo(0.35, 12);
    expect(chaseTauS(20)).toBeCloseTo(0.15, 12);
    expect(chaseTauS(100)).toBeCloseTo(0.1, 12);
    // A camera that lags with τ at speed v trails its goal by v·τ: 3 m at 20 m/s here, so the
    // aircraft stays within the 5.25 m + 3 m the chase distance leaves ahead of the camera.
    expect(20 * chaseTauS(20)).toBeCloseTo(3, 12);
  });

  test("chase, facing east: behind is west (−x)", () => {
    const { position } = cameraGoal("chase", [10, 2, -5], [0, 1], 0.5);
    // distance max(1.1, 2.25) = 2.25 m
    expect(position[0]).toBeCloseTo(7.75, 12);
    expect(position[2]).toBeCloseTo(-5, 12);
  });

  test("side: level with the aircraft, off its right side, looking straight at it", () => {
    // Facing north the right is east (+x); size 0.35 m → distance max(1.4, 1.75) = 1.75 m.
    const north = cameraGoal("side", [1, 0.5, 2], [1, 0], 0.35);
    expect(north.position[0]).toBeCloseTo(2.75, 12);
    expect(north.position[1]).toBeCloseTo(0.5, 12);
    expect(north.position[2]).toBeCloseTo(2, 12);
    expect(north.target).toEqual([1, 0.5, 2]);
    // Facing east the right is south (+z).
    const east = cameraGoal("side", [0, 3, 0], [0, 1], 0.1);
    expect(east.position[0]).toBeCloseTo(0, 12);
    expect(east.position[2]).toBeCloseTo(1.4, 12);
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
    expect(CAMERA_VIEWS).toEqual(["chase", "side", "pilot", "top"]);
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
