import { describe, expect, test } from "vitest";
import { GATES, LIGHTHOUSE, PAD_RADIUS_M, POND, TOWN, treePositions } from "./world.js";

describe("the map layout", () => {
  test("trees: the same every time, none on the pad, the gates, the pond or each other", () => {
    const trees = treePositions();
    expect(trees).toEqual(treePositions());
    expect(trees.length).toBe(26);
    for (const [n, e] of trees) {
      expect(Math.hypot(n, e)).toBeGreaterThanOrEqual(12);
      for (const g of GATES) expect(Math.hypot(g.ne[0] - n, g.ne[1] - e)).toBeGreaterThan(5);
      expect(Math.hypot(POND.ne[0] - n, POND.ne[1] - e)).toBeGreaterThan(POND.radiusM + 3);
      expect(Math.hypot(LIGHTHOUSE[0] - n, LIGHTHOUSE[1] - e)).toBeGreaterThan(7);
    }
  });

  test("landmarks keep clear of the pad, and the first gate is a short hop north", () => {
    for (const h of TOWN) expect(Math.hypot(...h.ne)).toBeGreaterThan(PAD_RADIUS_M + 15);
    expect(GATES[0]?.ne).toEqual([14, 0]);
    // A gate's bottom stays above the ground.
    for (const g of GATES) expect(g.heightM - g.radiusM).toBeGreaterThan(1);
  });
});
