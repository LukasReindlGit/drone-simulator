// The look of the flight view in one place (docs/09-art-direction.md): every colour, the outline
// width and the number of light bands. Bright, friendly and toy-like; the aircraft's accent colour
// is used by nothing in the terrain. Change the look here, not in the scene code.

/** Named colours, sRGB hex. Only these are used in the 3D view and the UI. */
export const PALETTE = {
  // Sky and air: a gentle gradient from the zenith to a warm horizon; the fog is the horizon.
  skyZenith: 0x4aa8f0,
  skyHorizon: 0xfbe7c6,
  cloud: 0xffffff,
  cloudShade: 0xd5e4f5,
  // Ground.
  grass: 0x7ccc5a,
  grassDark: 0x5fb04a,
  /** Texture only: the light patches of the grass, and its flowers. */
  grassLight: 0x93de6e,
  flowerWhite: 0xfffbe8,
  flowerYellow: 0xffe066,
  sun: 0xfffbe0,
  sunGlow: 0xffe9a8,
  sand: 0xf3dc9e,
  water: 0x4cc3ea,
  rock: 0xb9b3a8,
  // Landmarks.
  trunk: 0x9a6a43,
  leaf: 0x46ad4e,
  leafLight: 0x6fd05f,
  wall: 0xfff3dc,
  roof: 0xe8505b,
  roofBlue: 0x5a7bd8,
  stripe: 0xe8505b,
  white: 0xffffff,
  lamp: 0xfff1a8,
  gate: 0x9b5de5,
  pad: 0xc3c9dd,
  padMark: 0xffffff,
  // The aircraft: white body, one accent colour found nowhere in the terrain.
  aircraftBody: 0xfafafa,
  aircraftAccent: 0xff8c1a,
  /** Panels on the lower side of the aircraft: a paler shade of the accent. */
  aircraftLower: 0xffc98f,
  /** Flaps: a deeper shade of the accent, so they read as parts of their own on either colour. */
  aircraftFlap: 0xd2570a,
  motor: 0x3b4060,
  prop: 0xe9edf5,
  // Lines and shadows: never black, a dark blue-violet.
  outline: 0x2b2d42,
  shadowTint: 0x6a73b0,
  shadowBlob: 0x2b2d42,
  // UI.
  uiPanel: 0xffffff,
  uiText: 0x2b2d42,
  uiMuted: 0x7a7f99,
  uiGood: 0x2fbf71,
  uiWarn: 0xffb020,
  uiBad: 0xe8505b,
} as const;

export type ColorName = keyof typeof PALETTE;

/** Outline width in screen pixels (at a device pixel ratio of 1). */
export const OUTLINE_PX = 2.5;

/**
 * Light bands of the toon shading: the brightness of each band, darkest first. Three bands, and the
 * darkest is not black: the hemisphere light's ground colour (`shadowTint`) fills it.
 */
export const TOON_BANDS: readonly number[] = [0.45, 0.75, 1];

/** Fog: clear up to `near`, fully the horizon colour at `far`, m. */
export const FOG = { near: 70, far: 260 } as const;

/** Graphics quality: "high" has the shadow map and the grass texture, "low" the blob shadow only. */
export type Quality = "high" | "low";

/** The sun: where it stands (render world: x East, y up, z South), and how it looks in the sky. */
export const SUN = {
  /** Direction from the ground towards the sun (not normalised). */
  direction: [-40, 80, 30] as readonly [number, number, number],
  /** Angular radius of the disc, rad, and of its soft glow. */
  discRad: 0.045,
  glowRad: 0.2,
  /** How much of the glow colour is added at the disc's edge, 0..1. */
  glowStrength: 0.35,
} as const;

/** The grass texture: drawn once into a small canvas and tiled over the ground. */
export const GRASS_TEXTURE = {
  /** Texels per side of the tile (a power of two, so it has mipmaps). */
  sizePx: 256,
  /** Side of one tile on the ground, m. */
  tileM: 10,
  seed: 5,
  /** Soft patches of the dark green and the light green: count, and radius in texels (min, max). */
  patches: { count: 70, minPx: 12, maxPx: 38 },
  /** Tiny tufts (a dark short stroke) and flowers (a coloured dot), per tile. */
  tufts: 110,
  flowers: 14,
  flowerRadiusPx: 1.6,
  anisotropy: 4,
} as const;

/** The shadow map of the sun (quality "high"). */
export const SHADOWS = {
  /** Half the side of the square the shadow camera covers around the aircraft, m. */
  halfExtentM: 36,
  /** Shadow map side, texels. */
  mapSizePx: 2048,
  /** How far from the focus the light sits, m, and the depth range it covers. */
  lightDistanceM: 160,
  nearM: 10,
  farM: 320,
  /** Depth bias and normal bias against shadow acne. */
  bias: -0.0004,
  normalBias: 0.04,
  /** The aircraft's shadow focus is never taken higher than this above the ground, m. */
  maxFocusHeightM: 120,
} as const;

/** Quality: the default, and where the choice is remembered. */
export const GRAPHICS = {
  storageKey: "drone-sim-graphics",
  /** The default on touch devices and elsewhere. */
  defaultTouch: "low" as Quality,
  defaultDesktop: "high" as Quality,
} as const;

/** `#rrggbb` of a palette colour, for CSS. */
export function css(name: ColorName): string {
  return `#${PALETTE[name].toString(16).padStart(6, "0")}`;
}
