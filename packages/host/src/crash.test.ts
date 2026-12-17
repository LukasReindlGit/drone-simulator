import { quatFromAxisAngle, type TruthState, type Vec3 } from "@drone-sim/physics";
import { describe, expect, test } from "vitest";
import { contactReports, crashReason } from "./crash.js";
import { XWING_REST_HEIGHT_M, XWING_TAILSITTER } from "./xwing-tailsitter.js";

const UPRIGHT = quatFromAxisAngle([0, 1, 0], Math.PI / 2);

function truth(over: Partial<TruthState>): TruthState {
  return {
    timeS: 1,
    positionNed: [0, 0, -XWING_REST_HEIGHT_M],
    velocityNed: [0, 0, 0],
    accelerationNed: [0, 0, 0],
    attitudeNedFrd: UPRIGHT,
    angularRateFrd: [0, 0, 0],
    battery: { stateOfCharge: 1, voltageV: 16.8, currentA: 0 },
    ...over,
  };
}

/** Tip offset of the model: 0.26 m at 45°. */
const TIP = 0.26 * Math.SQRT1_2;

describe("contactReports", () => {
  test("upright at rest: gear on the ground, nose 0.2 m up, leading edges 0.12 m up", () => {
    // CG 0.1 m up. Body x points up, so a point's height is 0.1 + (x - x_cg):
    // gear -0.2 → 0, nose 0 → 0.2, wingtip leading edges -0.08 → 0.12.
    const r = contactReports(XWING_TAILSITTER, truth({}));
    const heights = r.map((c) => c.heightM);
    for (const h of heights.slice(0, 4)) expect(h).toBeCloseTo(0, 12);
    expect(heights[4]).toBeCloseTo(0.2, 12);
    for (const h of heights.slice(5)) expect(h).toBeCloseTo(0.12, 12);
    expect(r.map((c) => c.kind)).toEqual([
      ...new Array(4).fill("gear"),
      ...new Array(5).fill("structure"),
    ]);
  });

  test("sink rate: CG velocity plus ω × r, rotated to NED", () => {
    // ω = 1 rad/s about body y. Gear 0 at r = (-0.1, TIP, TIP) from the CG:
    // ω × r = (r_z, 0, -r_x) = (TIP, 0, 0.1) in FRD. Upright, body x is up (-D) and body z is
    // north, so in NED that is (0.1, 0, -TIP): rising at TIP m/s. Gear 2 has r_z = -TIP: sinking.
    const v: Vec3 = [0, 0, 0.5];
    const r = contactReports(
      XWING_TAILSITTER,
      truth({ velocityNed: v, angularRateFrd: [0, 1, 0] }),
    );
    expect(r[0]?.sinkRateMps).toBeCloseTo(0.5 - TIP, 12);
    expect(r[2]?.sinkRateMps).toBeCloseTo(0.5 + TIP, 12);
  });
});

describe("crashReason", () => {
  test("standing or touching down gently is no crash", () => {
    expect(crashReason(XWING_TAILSITTER, truth({}))).toBeUndefined();
    expect(crashReason(XWING_TAILSITTER, truth({ velocityNed: [0, 0, 1.5] }))).toBeUndefined();
  });

  test("gear hitting the ground faster than 1.5 m/s is a crash", () => {
    expect(crashReason(XWING_TAILSITTER, truth({ velocityNed: [0, 0, 1.51] }))).toBe(
      "gear contact 0 hit the ground at 1.51 m/s at t=1.000 s",
    );
  });

  test("gear moving fast above the ground is no crash", () => {
    const t = truth({ positionNed: [0, 0, -1], velocityNed: [0, 0, 3] });
    expect(crashReason(XWING_TAILSITTER, t)).toBeUndefined();
  });

  test("any structure point on the ground is a crash", () => {
    // Lying flat (level attitude) with the CG on the ground: the nose, 0.1 m ahead of the CG,
    // is at height 0; the lower gear points are below ground but not sinking.
    const t = truth({ positionNed: [0, 0, 0], attitudeNedFrd: [1, 0, 0, 0] });
    expect(crashReason(XWING_TAILSITTER, t)).toBe(
      "structure contact 4 touched the ground at t=1.000 s",
    );
  });
});
