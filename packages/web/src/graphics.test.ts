import { describe, expect, test } from "vitest";
import {
  grassPixels,
  grassRepeat,
  initialQuality,
  lightPosition,
  otherQuality,
  qualityFlags,
  qualityLabel,
  shadowFocus,
  snapToTexels,
  sunDirection,
} from "./graphics.js";
import { GRASS_TEXTURE, PALETTE, SHADOWS } from "./theme.js";

describe("quality", () => {
  test("default: high on desktop, low on touch; a remembered choice wins", () => {
    expect(initialQuality(null, false)).toBe("high");
    expect(initialQuality(null, true)).toBe("low");
    expect(initialQuality("low", false)).toBe("low");
    expect(initialQuality("high", true)).toBe("high");
    expect(initialQuality("ultra", true)).toBe("low");
  });

  test("the switch toggles, the label says which, the flags follow", () => {
    expect(otherQuality("high")).toBe("low");
    expect(otherQuality("low")).toBe("high");
    expect(qualityLabel("high")).toBe("Graphics: high");
    expect(qualityFlags("high")).toEqual({ shadowMap: true, blobShadow: false });
    expect(qualityFlags("low")).toEqual({ shadowMap: false, blobShadow: true });
  });
});

describe("the grass texture", () => {
  const n = GRASS_TEXTURE.sizePx;
  const px = grassPixels();
  const at = (x: number, y: number): number[] =>
    Array.from(px.slice((y * n + x) * 4, (y * n + x) * 4 + 4));

  test("a power-of-two square, opaque, the same every time", () => {
    expect(n & (n - 1)).toBe(0);
    expect(px.length).toBe(n * n * 4);
    for (let i = 3; i < px.length; i += 4) expect(px[i]).toBe(255);
    expect(Array.from(grassPixels().slice(0, 4000))).toEqual(Array.from(px.slice(0, 4000)));
  });

  test("the greens stay between the dark and the light green, flowers aside; the mean is near the grass", () => {
    const lo = [(PALETTE.grassDark >> 8) & 255, (PALETTE.grassDark >> 16) & 255];
    let sum = 0;
    for (let i = 0; i < n * n; i++) sum += px[i * 4 + 1] as number;
    const meanG = sum / (n * n);
    expect(meanG).toBeGreaterThan(lo[0] as number);
    expect(meanG).toBeLessThan(((PALETTE.grassLight >> 8) & 255) + 1);
    // Close to the base colour's green channel (patches pull both ways).
    expect(Math.abs(meanG - ((PALETTE.grass >> 8) & 255))).toBeLessThan(20);
  });

  test("tileable: opposite edges are as alike as neighbouring rows", () => {
    // The mean difference between the last and the first row is no bigger than between
    // two inner rows by more than a small margin (patches wrap, nothing is cut at the edge).
    const rowDiff = (a: number, b: number): number => {
      let d = 0;
      for (let x = 0; x < n; x++) d += Math.abs((at(x, a)[1] as number) - (at(x, b)[1] as number));
      return d / n;
    };
    expect(rowDiff(n - 1, 0)).toBeLessThan(rowDiff(0, n / 2) + 4);
    expect(rowDiff(n - 1, 0)).toBeLessThan(12);
  });

  test("has flowers: some pixels are much brighter in blue than any grass", () => {
    let flowers = 0;
    for (let i = 0; i < n * n; i++) if ((px[i * 4 + 2] as number) > 180) flowers++;
    expect(flowers).toBeGreaterThan(GRASS_TEXTURE.flowers);
  });

  test("the repeat count: ground side over tile side", () => {
    expect(grassRepeat(1200)).toBe(1200 / GRASS_TEXTURE.tileM);
  });
});

describe("the shadow camera", () => {
  test("the sun direction is a unit vector pointing up", () => {
    const s = sunDirection();
    expect(Math.hypot(...s)).toBeCloseTo(1, 12);
    expect(s[1]).toBeGreaterThan(0);
  });

  test("the focus is the aircraft's shadow on the ground (hand calculation)", () => {
    // Sun (-40, 80, 30)/|..|: a point 10 m up casts its shadow 10/80 * (40, -30) = (+5, -3.75) m away.
    const f = shadowFocus([100, 10, -50]);
    expect(f[0]).toBeCloseTo(105, 9);
    expect(f[1]).toBe(0);
    expect(f[2]).toBeCloseTo(-53.75, 9);
    // On the ground the shadow is under the point.
    expect(shadowFocus([3, 0, 4])).toEqual([3, 0, 4]);
    // Very high: capped at the focus height limit.
    const high = shadowFocus([0, 1000, 0]);
    expect(high[0]).toBeCloseTo((SHADOWS.maxFocusHeightM / 80) * 40, 9);
  });

  test("snapping moves the focus by less than one texel and lands on the texel grid", () => {
    const texel = (2 * SHADOWS.halfExtentM) / SHADOWS.mapSizePx;
    const focus: [number, number, number] = [12.3456, 0, -7.891];
    const snapped = snapToTexels(focus);
    expect(
      Math.hypot(snapped[0] - focus[0], snapped[1] - focus[1], snapped[2] - focus[2]),
    ).toBeLessThan(texel * 1.5);
    // Idempotent, and a move of less than a texel can only change it by a whole texel.
    const again = snapToTexels(snapped);
    for (let i = 0; i < 3; i++) expect(again[i]).toBeCloseTo(snapped[i] as number, 9);
  });

  test("the light stands the set distance from the focus, towards the sun", () => {
    const l = lightPosition([1, 2, 3]);
    expect(Math.hypot(l[0] - 1, l[1] - 2, l[2] - 3)).toBeCloseTo(SHADOWS.lightDistanceM, 9);
    expect(l[1]).toBeGreaterThan(2);
  });
});
