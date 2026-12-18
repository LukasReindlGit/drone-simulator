import type { StateMessage } from "@drone-sim/protocol";
import { describe, expect, test } from "vitest";
import { interpolate, SnapshotBuffer, slerp } from "./interpolation.js";

const snap = (t: number, pos: [number, number, number], motors = [0]): StateMessage => ({
  v: 1,
  type: "state",
  t,
  pos_ned: pos,
  q_ned_frd: [1, 0, 0, 0],
  motors,
  rtf: 1,
});

describe("slerp", () => {
  test("halfway between no turn and 90° about z is 45° about z", () => {
    const h = Math.SQRT1_2;
    const q = slerp([1, 0, 0, 0], [h, 0, 0, h], 0.5);
    const half = Math.PI / 8; // 45° / 2
    expect(q[0]).toBeCloseTo(Math.cos(half), 12);
    expect(q[3]).toBeCloseTo(Math.sin(half), 12);
  });

  test("takes the short way: q and -q are the same rotation", () => {
    const q = slerp([1, 0, 0, 0], [-1, 0, 0, 0], 0.5);
    expect(Math.abs(q[0])).toBeCloseTo(1, 12);
  });

  test("returns the ends at 0 and 1, and stays a unit quaternion", () => {
    const h = Math.SQRT1_2;
    const b = [h, h, 0, 0] as const;
    expect(slerp([1, 0, 0, 0], b, 0)[0]).toBeCloseTo(1, 12);
    expect(slerp([1, 0, 0, 0], b, 1)[1]).toBeCloseTo(h, 12);
    expect(Math.hypot(...slerp([1, 0, 0, 0], b, 0.3))).toBeCloseTo(1, 12);
  });
});

describe("interpolate", () => {
  test("is linear in position and motors, and clamps alpha", () => {
    const a = snap(0, [0, 0, 0], [0.2]);
    const b = snap(1, [2, 4, -6], [0.6]);
    const p = interpolate(a, b, 0.25);
    expect(p.posNed).toEqual([0.5, 1, -1.5]);
    expect(p.motors[0]).toBeCloseTo(0.3, 12);
    expect(interpolate(a, b, 7).posNed).toEqual([2, 4, -6]);
    expect(interpolate(a, b, -1).posNed).toEqual([0, 0, 0]);
  });

  test("interpolates the flap angles (#35); none without them", () => {
    const a = { ...snap(0, [0, 0, 0]), flap_angles: [0, -0.4] };
    const b = { ...snap(1, [0, 0, 0]), flap_angles: [0.2, 0] };
    const p = interpolate(a, b, 0.25);
    expect(p.flaps?.[0]).toBeCloseTo(0.05, 12);
    expect(p.flaps?.[1]).toBeCloseTo(-0.3, 12);
    expect(interpolate(snap(0, [0, 0, 0]), snap(1, [0, 0, 0]), 0.5).flaps).toEqual([]);
  });
});

describe("SnapshotBuffer", () => {
  test("has no pose before the first snapshot, and holds the first", () => {
    const buf = new SnapshotBuffer();
    expect(buf.pose(0)).toBeUndefined();
    buf.push(snap(0, [1, 2, 3]), 100);
    expect(buf.pose(500)?.posNed).toEqual([1, 2, 3]);
  });

  test("renders one snapshot behind: the older at arrival, the newer one interval later", () => {
    const buf = new SnapshotBuffer();
    buf.push(snap(0, [0, 0, 0]), 100);
    buf.push(snap(0.016, [1, 0, 0]), 120);
    expect(buf.pose(120)?.posNed[0]).toBe(0);
    expect(buf.pose(130)?.posNed[0]).toBeCloseTo(0.5, 12);
    expect(buf.pose(140)?.posNed[0]).toBe(1);
    expect(buf.pose(900)?.posNed[0]).toBe(1);
  });

  test("a restart of the simulation clock does not interpolate across the jump", () => {
    const buf = new SnapshotBuffer();
    buf.push(snap(5, [9, 9, 9]), 100);
    buf.push(snap(0.01, [0, 0, 0]), 120);
    expect(buf.pose(120)?.posNed).toEqual([0, 0, 0]);
    expect(buf.latest?.t).toBe(0.01);
  });
});
