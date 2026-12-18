// The pure parts of the graphics (#41): the quality setting, the pixels of the grass texture and
// where the sun's shadow camera stands. No Three.js and no DOM here, so they are unit-tested;
// world.ts and main.ts put them on the screen. Every number comes from theme.ts.
import { GRAPHICS, GRASS_TEXTURE, PALETTE, type Quality, SHADOWS, SUN } from "./theme.js";

/** The quality to start with: what was remembered, else "low" on touch devices and "high" elsewhere. */
export function initialQuality(saved: string | null, touchDevice: boolean): Quality {
  if (saved === "high" || saved === "low") return saved;
  return touchDevice ? GRAPHICS.defaultTouch : GRAPHICS.defaultDesktop;
}

export function otherQuality(q: Quality): Quality {
  return q === "high" ? "low" : "high";
}

/** What the switch says. */
export function qualityLabel(q: Quality): string {
  return `Graphics: ${q}`;
}

/** What high quality turns on: the shadow map and the textured grass. */
export function qualityFlags(q: Quality): { shadowMap: boolean; blobShadow: boolean } {
  return { shadowMap: q === "high", blobShadow: q === "low" };
}

/** Deterministic pseudo-random numbers (a 32-bit LCG, Numerical Recipes' constants), 0..1. */
function random(seed: number): () => number {
  let s = seed >>> 0;
  return () => {
    s = (Math.imul(s, 1664525) + 1013904223) >>> 0;
    return s / 2 ** 32;
  };
}

const rgb = (hex: number): [number, number, number] => [
  (hex >> 16) & 255,
  (hex >> 8) & 255,
  hex & 255,
];

/**
 * RGBA pixels (sRGB bytes) of one tile of grass, `GRASS_TEXTURE.sizePx` square, tileable: every
 * shape wraps around the edges. The grass colour as a base, soft round patches of the dark and the
 * light green, a few tiny tufts (short dark strokes) and flowers (small dots).
 */
export function grassPixels(): Uint8ClampedArray<ArrayBuffer> {
  const { sizePx: n, seed, patches, tufts, flowers, flowerRadiusPx } = GRASS_TEXTURE;
  const px = new Float32Array(n * n * 3);
  const base = rgb(PALETTE.grass);
  for (let i = 0; i < n * n; i++) px.set(base, i * 3);
  const wrap = (v: number): number => ((v % n) + n) % n;
  /** Blends `color` into pixel (x, y) with weight `w` (0..1). */
  const blend = (x: number, y: number, color: [number, number, number], w: number): void => {
    const o = (wrap(Math.round(y)) * n + wrap(Math.round(x))) * 3;
    for (let c = 0; c < 3; c++) {
      px[o + c] = (px[o + c] as number) * (1 - w) + (color[c] as number) * w;
    }
  };
  const r = random(seed);
  const dark = rgb(PALETTE.grassDark);
  const light = rgb(PALETTE.grassLight);
  for (let p = 0; p < patches.count; p++) {
    const cx = r() * n;
    const cy = r() * n;
    const radius = patches.minPx + r() * (patches.maxPx - patches.minPx);
    const color = p % 2 === 0 ? dark : light;
    const reach = Math.ceil(radius);
    for (let dy = -reach; dy <= reach; dy++) {
      for (let dx = -reach; dx <= reach; dx++) {
        const d = Math.hypot(dx, dy) / radius;
        if (d >= 1) continue;
        // A soft edge: full in the middle, nothing at the rim (smoothstep), at most half strength.
        const t = 1 - d;
        blend(cx + dx, cy + dy, color, 0.5 * t * t * (3 - 2 * t));
      }
    }
  }
  for (let t = 0; t < tufts; t++) {
    const x = r() * n;
    const y = r() * n;
    for (let k = 0; k < 3; k++) blend(x + (k - 1) * 0.5, y - k, dark, 0.9);
  }
  const petals = [rgb(PALETTE.flowerWhite), rgb(PALETTE.flowerYellow)];
  for (let f = 0; f < flowers; f++) {
    const x = r() * n;
    const y = r() * n;
    const color = petals[f % petals.length] as [number, number, number];
    const reach = Math.ceil(flowerRadiusPx);
    for (let dy = -reach; dy <= reach; dy++) {
      for (let dx = -reach; dx <= reach; dx++) {
        if (Math.hypot(dx, dy) <= flowerRadiusPx) blend(x + dx, y + dy, color, 1);
      }
    }
  }
  const out = new Uint8ClampedArray(n * n * 4);
  for (let i = 0; i < n * n; i++) {
    for (let c = 0; c < 3; c++) out[i * 4 + c] = px[i * 3 + c] as number;
    out[i * 4 + 3] = 255;
  }
  return out;
}

/** How often the grass tile repeats over a ground of side `groundM`. */
export function grassRepeat(groundM: number): number {
  return groundM / GRASS_TEXTURE.tileM;
}

type V3 = [number, number, number];

/** The unit vector towards the sun. */
export function sunDirection(): V3 {
  const [x, y, z] = SUN.direction;
  const len = Math.hypot(x, y, z);
  return [x / len, y / len, z / len];
}

/**
 * Where the shadow camera looks: the point on the ground where the shadow of the aircraft at
 * `pos` (render world) falls, with the aircraft's height capped at `SHADOWS.maxFocusHeightM`. A
 * point at height h casts its shadow h / sun_y of the way along the sun's horizontal direction.
 */
export function shadowFocus(pos: V3): V3 {
  const s = sunDirection();
  const h = Math.min(Math.max(pos[1], 0), SHADOWS.maxFocusHeightM);
  const k = h / s[1];
  return [pos[0] - s[0] * k, 0, pos[2] - s[2] * k];
}

/**
 * The focus moved to a whole number of shadow-map texels in the light's own plane (right and up as
 * seen from the sun), so the shadow edges do not crawl when the camera follows the aircraft.
 */
export function snapToTexels(focus: V3): V3 {
  const s = sunDirection();
  // right = normalize(up × s), up' = s × right (both perpendicular to the light direction).
  const rl = Math.hypot(s[2], s[0]);
  const right: V3 = [s[2] / rl, 0, -s[0] / rl];
  const up: V3 = [
    s[1] * right[2] - s[2] * right[1],
    s[2] * right[0] - s[0] * right[2],
    s[0] * right[1] - s[1] * right[0],
  ];
  const texelM = (2 * SHADOWS.halfExtentM) / SHADOWS.mapSizePx;
  const dot = (a: V3, b: V3): number => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const dr = Math.round(dot(focus, right) / texelM) * texelM - dot(focus, right);
  const du = Math.round(dot(focus, up) / texelM) * texelM - dot(focus, up);
  return [
    focus[0] + right[0] * dr + up[0] * du,
    focus[1] + right[1] * dr + up[1] * du,
    focus[2] + right[2] * dr + up[2] * du,
  ];
}

/** The light's position for a focus: `SHADOWS.lightDistanceM` from it, towards the sun. */
export function lightPosition(focus: V3): V3 {
  const s = sunDirection();
  const d = SHADOWS.lightDistanceM;
  return [focus[0] + s[0] * d, focus[1] + s[1] * d, focus[2] + s[2] * d];
}
