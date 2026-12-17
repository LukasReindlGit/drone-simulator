import { describe, expect, test } from "vitest";
import { combineMass, cuboidMass, pointMass, rotationFromDeg } from "./mass.js";
import type { Mat3, Vec3 } from "./sim-model.js";

function expectVec(actual: Vec3, expected: Vec3, digits = 12) {
  actual.forEach((x, i) => {
    expect(x).toBeCloseTo(expected[i] ?? Number.NaN, digits);
  });
}

function expectMat(actual: Mat3, expected: Mat3, digits = 12) {
  actual.forEach((row, i) => {
    expectVec(row, expected[i] ?? [Number.NaN, Number.NaN, Number.NaN], digits);
  });
}

/** Four 0.05 kg motors at x = -0.03, y = ±0.1, z = ±0.1, and a 0.2 kg battery at x = -0.1. */
const motors = [
  pointMass(0.05, [-0.03, 0.1, 0.1]),
  pointMass(0.05, [-0.03, -0.1, -0.1]),
  pointMass(0.05, [-0.03, -0.1, 0.1]),
  pointMass(0.05, [-0.03, 0.1, -0.1]),
];

describe("combineMass", () => {
  test("a symmetric layout puts the CG on the centreline", () => {
    const m = combineMass([...motors, pointMass(0.2, [-0.1, 0, 0])]);
    // m = 4 · 0.05 + 0.2 = 0.4; x = (0.2 · -0.03 + 0.2 · -0.1) / 0.4 = -0.065.
    expect(m.massKg).toBeCloseTo(0.4, 12);
    expectVec(m.cgBody, [-0.065, 0, 0]);
    // Ixx = Σ m(dy² + dz²) = 4 · 0.05 · (0.01 + 0.01) = 0.004.
    // Iyy = Σ m(dx² + dz²): motors dx = 0.035: 4 · 0.05 · (0.001225 + 0.01) = 0.002245;
    // battery dx = -0.035: 0.2 · 0.001225 = 0.000245; together 0.00249. Izz the same with dy.
    // Every product of inertia cancels between the mirrored motors.
    expectMat(m.inertiaBody, [
      [0.004, 0, 0],
      [0, 0.00249, 0],
      [0, 0, 0.00249],
    ]);
  });

  test("a shifted battery moves the CG and couples x and y", () => {
    const m = combineMass([...motors, pointMass(0.2, [-0.1, 0.02, 0])]);
    // y = 0.2 · 0.02 / 0.4 = 0.01.
    expectVec(m.cgBody, [-0.065, 0.01, 0]);
    // Ixx = Σ m(dy² + dz²): motors dy = 0.09, 0.09, -0.11, -0.11 (twice each), dz² = 0.01:
    // 0.05 · (2 · 0.0081 + 2 · 0.0121 + 4 · 0.01) = 0.00402; battery 0.2 · 0.01² = 0.00002.
    expect(m.inertiaBody[0][0]).toBeCloseTo(0.00404, 12);
    // Ixy = -Σ m·dx·dy: motors 0.05 · 0.035 · (0.09 + 0.09 - 0.11 - 0.11) = -0.00007,
    // battery 0.2 · -0.035 · 0.01 = -0.00007; Ixy = 0.00014, symmetric.
    expect(m.inertiaBody[0][1]).toBeCloseTo(0.00014, 12);
    expect(m.inertiaBody[1][0]).toBeCloseTo(0.00014, 12);
    // Iyy does not see y: unchanged 0.00249. Izz = Σ m(dx² + dy²):
    // 0.05 · (4 · 0.001225 + 2 · 0.0081 + 2 · 0.0121) + 0.2 · (0.001225 + 0.0001)
    // = 0.002265 + 0.000265 = 0.00253.
    expect(m.inertiaBody[1][1]).toBeCloseTo(0.00249, 12);
    expect(m.inertiaBody[2][2]).toBeCloseTo(0.00253, 12);
    expect(m.inertiaBody[0][2]).toBeCloseTo(0, 12);
    expect(m.inertiaBody[1][2]).toBeCloseTo(0, 12);
  });

  test("keeps each body's own inertia and adds the offset term (parallel axis theorem)", () => {
    const own: Mat3 = [
      [0.001, 0, 0],
      [0, 0.002, 0],
      [0, 0, 0.003],
    ];
    const m = combineMass([
      { massKg: 1, cgBody: [0, 0, 0], inertiaBody: own },
      pointMass(1, [0, 0, 0.2]),
    ]);
    // CG at z = 0.1, each body 0.1 away: Ixx = 0.001 + 2 · 1 · 0.01 = 0.021, Iyy = 0.022,
    // Izz = 0.003 (both on the z axis).
    expectVec(m.cgBody, [0, 0, 0.1]);
    expectMat(m.inertiaBody, [
      [0.021, 0, 0],
      [0, 0.022, 0],
      [0, 0, 0.003],
    ]);
  });

  test("rejects nothing to combine", () => {
    expect(() => combineMass([])).toThrow("the total mass must be positive");
  });
});

describe("cuboidMass", () => {
  test("a uniform box: m/12 · (w² + h², l² + h², l² + w²)", () => {
    const box = cuboidMass(0.12, [0.1, 0.04, 0.02], [-0.1, 0, 0]);
    // 0.12/12 · (0.0016 + 0.0004) = 0.00002; · (0.01 + 0.0004) = 0.000104;
    // · (0.01 + 0.0016) = 0.000116.
    expect(box.massKg).toBe(0.12);
    expectVec(box.cgBody, [-0.1, 0, 0]);
    expectMat(box.inertiaBody, [
      [0.00002, 0, 0],
      [0, 0.000104, 0],
      [0, 0, 0.000116],
    ]);
  });

  test("turned by 90° yaw, its length lies along body y", () => {
    const box = cuboidMass(0.12, [0.1, 0.04, 0.02], [0, 0, 0], rotationFromDeg([0, 0, 90]));
    expectMat(box.inertiaBody, [
      [0.000104, 0, 0],
      [0, 0.00002, 0],
      [0, 0, 0.000116],
    ]);
  });

  test("turned by 45° roll, its y-z products appear", () => {
    const box = cuboidMass(0.12, [0.1, 0.04, 0.02], [0, 0, 0], rotationFromDeg([45, 0, 0]));
    // R·diag(a, b, c)·Rᵀ about x by 45°: Iyy = Izz = (b + c)/2 = 0.00011,
    // Iyz = (b - c)/2 = -0.000006.
    expectMat(box.inertiaBody, [
      [0.00002, 0, 0],
      [0, 0.00011, -0.000006],
      [0, -0.000006, 0.00011],
    ]);
  });
});

describe("rotationFromDeg", () => {
  test("is the Z-Y-X sequence: yaw turns x to y, pitch turns x up (-z), roll turns y to z", () => {
    const col = (m: Mat3, j: 0 | 1 | 2): Vec3 => [m[0][j], m[1][j], m[2][j]];
    expectVec(col(rotationFromDeg([0, 0, 90]), 0), [0, 1, 0]);
    expectVec(col(rotationFromDeg([0, 90, 0]), 0), [0, 0, -1]);
    expectVec(col(rotationFromDeg([90, 0, 0]), 1), [0, 0, 1]);
    // Yaw 90° after pitch 90°: x points up regardless of the yaw; y is turned to -x.
    const r = rotationFromDeg([0, 90, 90]);
    expectVec(col(r, 0), [0, 0, -1]);
    expectVec(col(r, 1), [-1, 0, 0]);
  });
});
