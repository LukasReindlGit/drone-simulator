import { describe, expect, test } from "vitest";
import { nedToThree, nedToThreeQuat, type Q4, type V3 } from "./coords.js";

/** Rotates v by the unit quaternion [w, x, y, z]: v' = v + 2w(u × v) + 2u × (u × v). */
function rotate([w, x, y, z]: Q4, v: V3): V3 {
  const cross = (a: V3, b: V3): V3 => [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
  const u: V3 = [x, y, z];
  const t = cross(u, v);
  const s = cross(u, [t[0], t[1], t[2]]);
  return [v[0] + 2 * (w * t[0] + s[0]), v[1] + 2 * (w * t[1] + s[1]), v[2] + 2 * (w * t[2] + s[2])];
}

describe("nedToThree", () => {
  test("north is -z (the render world looks south), east is +x, down is -y", () => {
    expect(nedToThree([1, 0, 0])).toEqual([0, 0, -1]);
    expect(nedToThree([0, 1, 0])).toEqual([1, 0, 0]);
    expect(nedToThree([0, 0, 1])).toEqual([0, -1, 0]);
  });

  test("a point 3 m north, 2 m east and 5 m above the ground (down = -5)", () => {
    expect(nedToThree([3, 2, -5])).toEqual([2, 5, -3]);
  });

  test("keeps handedness: north × east = down maps to (-z) × x = -y", () => {
    // In a right-handed frame, n × e = d. In the render world: (0,0,-1) × (1,0,0) = (0,-1,0).
    const [n, e, d] = [nedToThree([1, 0, 0]), nedToThree([0, 1, 0]), nedToThree([0, 0, 1])];
    const cross = [
      (n[1] ?? 0) * (e[2] ?? 0) - (n[2] ?? 0) * (e[1] ?? 0),
      (n[2] ?? 0) * (e[0] ?? 0) - (n[0] ?? 0) * (e[2] ?? 0),
      (n[0] ?? 0) * (e[1] ?? 0) - (n[1] ?? 0) * (e[0] ?? 0),
    ];
    expect(cross).toEqual([...d].map((x) => (x === 0 ? 0 : x)));
  });

  test("keeps lengths", () => {
    const v: V3 = [3, -4, 12];
    expect(Math.hypot(...nedToThree(v))).toBeCloseTo(13, 12);
  });
});

describe("nedToThreeQuat", () => {
  test("the identity stays the identity", () => {
    expect(nedToThreeQuat([1, 0, 0, 0])).toEqual([0, 0, 0, 1]);
  });

  test("yaw of 90° to the right (about down) is a turn of 90° clockwise seen from above", () => {
    // Body forward (north) turns to east. In the render world: -z turns to +x, i.e. about +y by -90°
    // (the right-hand rule about up turns -z towards -x; clockwise from above turns it to +x).
    const h = Math.SQRT1_2;
    const q = nedToThreeQuat([h, 0, 0, h]); // 90° about down
    expect(q[0]).toBeCloseTo(0, 12);
    expect(q[1]).toBeCloseTo(-h, 12); // about up, negative
    expect(q[2]).toBeCloseTo(0, 12);
    expect(q[3]).toBeCloseTo(h, 12);
  });

  test("rotating then converting equals converting then rotating, for an arbitrary attitude", () => {
    // 120° about the axis (1, 1, 1)/√3 (n, e, d): cyclic permutation of the axes.
    const half = (2 * Math.PI) / 3 / 2;
    const s = Math.sin(half) / Math.sqrt(3);
    const q: Q4 = [Math.cos(half), s, s, s];
    const v: V3 = [1, 2, 3];
    const viaNed = nedToThree(rotate(q, v));
    const [qx, qy, qz, qw] = nedToThreeQuat(q);
    const viaThree = rotate([qw, qx, qy, qz], nedToThree(v));
    for (let i = 0; i < 3; i++) expect(viaThree[i]).toBeCloseTo(viaNed[i] ?? Number.NaN, 12);
    // Hand calculation: this rotation maps (n, e, d) → (d, n, e): (1,2,3) → (3,1,2) in NED,
    // which is (x, y, z) = (1, -2, -3) in the render world.
    expect(viaNed[0]).toBeCloseTo(1, 12);
    expect(viaNed[1]).toBeCloseTo(-2, 12);
    expect(viaNed[2]).toBeCloseTo(-3, 12);
  });

  test("a tailsitter standing on its tail (pitch +90°) has its nose pointing up", () => {
    // +90° about the body's right wing (axis y): forward (1,0,0) → (cos 90°, 0, -sin 90°) = up,
    // which is NED (0, 0, -1) and (0, 1, 0) in the render world.
    const h = Math.SQRT1_2;
    const [qx, qy, qz, qw] = nedToThreeQuat([h, 0, h, 0]);
    const nose = rotate([qw, qx, qy, qz], nedToThree([1, 0, 0]));
    expect(nose[0]).toBeCloseTo(0, 12);
    expect(nose[1]).toBeCloseTo(1, 12);
    expect(nose[2]).toBeCloseTo(0, 12);
  });
});
