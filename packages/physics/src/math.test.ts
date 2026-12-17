import { describe, expect, test } from "vitest";
import {
  cross,
  invert,
  mulMatVec,
  quatFromAxisAngle,
  quatMul,
  rotate,
  rotateInverse,
} from "./math.js";

function expectVec(actual: readonly number[], expected: readonly number[], digits = 12) {
  expect(actual.length).toBe(expected.length);
  actual.forEach((v, i) => {
    expect(v).toBeCloseTo(expected[i] as number, digits);
  });
}

describe("vectors and matrices", () => {
  test("cross product of the axes is right-handed", () => {
    expectVec(cross([1, 0, 0], [0, 1, 0]), [0, 0, 1]);
  });

  test("inverse of a hand-calculated matrix", () => {
    // [[2, 1, 0], [1, 3, 0], [0, 0, 4]]: det = 4·(2·3 - 1·1) = 20.
    // Inverse of the 2x2 block: [[3, -1], [-1, 2]] / 5; the last entry 1/4.
    const inv = invert([
      [2, 1, 0],
      [1, 3, 0],
      [0, 0, 4],
    ]);
    expectVec(inv[0], [0.6, -0.2, 0]);
    expectVec(inv[1], [-0.2, 0.4, 0]);
    expectVec(inv[2], [0, 0, 0.25]);
  });

  test("a singular matrix is rejected", () => {
    expect(() =>
      invert([
        [1, 2, 3],
        [2, 4, 6],
        [0, 0, 1],
      ]),
    ).toThrow(RangeError);
  });

  test("matrix times vector", () => {
    expectVec(
      mulMatVec(
        [
          [1, 2, 3],
          [0, 1, 0],
          [0, 0, 2],
        ],
        [1, 1, 1],
      ),
      [6, 1, 2],
    );
  });
});

describe("quaternions, scalar first, NED from FRD", () => {
  test("pitch +90° (nose up) points body forward at NED up", () => {
    const q = quatFromAxisAngle([0, 1, 0], Math.PI / 2);
    expectVec(rotate(q, [1, 0, 0]), [0, 0, -1]);
    // Body down then points north, body right stays east.
    expectVec(rotate(q, [0, 0, 1]), [1, 0, 0]);
    expectVec(rotate(q, [0, 1, 0]), [0, 1, 0]);
  });

  test("yaw +90° points body forward east", () => {
    const q = quatFromAxisAngle([0, 0, 1], Math.PI / 2);
    expectVec(rotate(q, [1, 0, 0]), [0, 1, 0]);
    expectVec(rotateInverse(q, [0, 1, 0]), [1, 0, 0]);
  });

  test("composition: q_a ⊗ q_b applies q_b first", () => {
    const yaw = quatFromAxisAngle([0, 0, 1], Math.PI / 2);
    const pitch = quatFromAxisAngle([0, 1, 0], Math.PI / 2);
    // Yaw east, then pitch the nose up about the new right axis: forward still points up.
    expectVec(rotate(quatMul(yaw, pitch), [1, 0, 0]), [0, 0, -1]);
    // Body down points along the yawed forward direction, east.
    expectVec(rotate(quatMul(yaw, pitch), [0, 0, 1]), [0, 1, 0]);
  });
});
