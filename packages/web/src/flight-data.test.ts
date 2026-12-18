import { describe, expect, test } from "vitest";
import type { Q4 } from "./coords.js";
import {
  climbRate,
  groundSpeed,
  heading,
  heightAboveGround,
  rotate,
  tiltDeg,
} from "./flight-data.js";

const S = Math.SQRT1_2;
/** Pitched up 90° about body y: the tailsitter on its pad (q = [cos 45°, 0, sin 45°, 0]). */
const NOSE_UP: Q4 = [S, 0, S, 0];
/** Yawed 90° right about NED down: facing east. */
const FACING_EAST: Q4 = [S, 0, 0, S];

function close(a: readonly number[], b: readonly number[]): void {
  for (const [i, x] of a.entries()) expect(x).toBeCloseTo(b[i] as number, 12);
}

describe("rotate", () => {
  test("identity leaves the vector", () => {
    close(rotate([1, 0, 0, 0], [1, 2, 3]), [1, 2, 3]);
  });

  test("nose up: body forward is up (NED down -1), body down is north", () => {
    // Hand calculation: a +90° pitch turns x onto -z and z onto +x.
    close(rotate(NOSE_UP, [1, 0, 0]), [0, 0, -1]);
    close(rotate(NOSE_UP, [0, 0, 1]), [1, 0, 0]);
    close(rotate(NOSE_UP, [0, 1, 0]), [0, 1, 0]);
  });

  test("facing east: body forward is east", () => {
    close(rotate(FACING_EAST, [1, 0, 0]), [0, 1, 0]);
  });
});

describe("heightAboveGround", () => {
  test("the lowest point counts, not the CG", () => {
    // CG 0.3 m up; the tail 0.25 m behind the CG (body -x) points down when the nose is up:
    // 0.3 - 0.25 = 0.05 m.
    const h = heightAboveGround([0, 0, -0.3], NOSE_UP, [
      [-0.25, 0, 0],
      [0.1, 0, 0],
    ]);
    expect(h).toBeCloseTo(0.05, 12);
  });

  test("never below 0, and the CG's height without points", () => {
    expect(heightAboveGround([0, 0, -0.1], NOSE_UP, [[-0.25, 0, 0]])).toBe(0);
    expect(heightAboveGround([5, 5, -3], NOSE_UP, [])).toBe(3);
  });
});

describe("speeds", () => {
  test("ground speed is the horizontal part; climb is up", () => {
    expect(groundSpeed([3, 4, -2])).toBe(5);
    expect(climbRate([3, 4, -2])).toBe(2);
    expect(climbRate([0, 0, 0])).toBe(0);
  });
});

describe("tiltDeg", () => {
  test("0 with the nose straight up, 90 level, 180 straight down (hand calculation)", () => {
    expect(tiltDeg(NOSE_UP)).toBeCloseTo(0, 9);
    // Identity: nose along north, level.
    expect(tiltDeg([1, 0, 0, 0])).toBeCloseTo(90, 9);
    // Pitched 45° up about body y: nose up component sin 45° → 45° from straight up.
    const half = Math.PI / 8;
    expect(tiltDeg([Math.cos(half), 0, Math.sin(half), 0])).toBeCloseTo(90 - 45, 9);
    // Pitched 90° down: the nose points to the ground.
    expect(tiltDeg([S, 0, -S, 0])).toBeCloseTo(180, 9);
  });
});

describe("heading", () => {
  test("a tailsitter on its pad faces with its belly: north", () => {
    close(heading(NOSE_UP) as number[], [1, 0]);
  });

  test("level flight faces with its nose", () => {
    close(heading([1, 0, 0, 0]) as number[], [1, 0]);
    close(heading(FACING_EAST) as number[], [0, 1]);
  });

  test("half way through the transition (pitch 45°) still north", () => {
    const c = Math.cos(Math.PI / 8);
    const s = Math.sin(Math.PI / 8);
    close(heading([c, 0, s, 0]) as number[], [1, 0]);
  });

  test("pitched past vertical to 135° there is no heading", () => {
    // Hand calculation: x = (cos 135°, 0, −sin 135°) = (−S, 0, −S), z = (sin 135°, 0, cos 135°) =
    // (S, 0, −S): the horizontal parts cancel.
    const c = Math.cos((3 * Math.PI) / 8);
    const s = Math.sin((3 * Math.PI) / 8);
    expect(heading([c, 0, s, 0])).toBeUndefined();
  });
});
