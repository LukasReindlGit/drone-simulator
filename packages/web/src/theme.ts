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

/** `#rrggbb` of a palette colour, for CSS. */
export function css(name: ColorName): string {
  return `#${PALETTE[name].toString(16).padStart(6, "0")}`;
}
