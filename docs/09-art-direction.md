# Art direction

The look of the flight view, map and UI: **bright, friendly, toy-like, in the spirit of modern console games on the Nintendo Switch.** Original work only: no characters, logos, fonts, music or assets from any existing game.

## Principles
- **Toon shading, not realism.** Stepped light (2-3 bands) with a soft shadow tint instead of black, on every surface.
- **Thin dark outlines** on the aircraft and landmarks so shapes read at a glance, also on a small phone screen.
- **Saturated, harmonious palette.** Sky blue to warm horizon, grass green, sandy paths, one accent color for the aircraft that never appears in the terrain. Define it once as named tokens and use only those.
- **Chunky, simple geometry.** Low-poly, rounded edges, big readable shapes (hills, trees, a lighthouse, ring gates, a small town, a pond). Scale is conveyed by landmarks, not texture detail.
- **Soft atmosphere.** Gentle gradient sky, a few stylised clouds, distance fog in the horizon color.
- **Juicy but quiet feedback.** Short squash-and-stretch on takeoff and landing, a simple dust puff, a soft shadow blob under the aircraft that shows height above ground.
- **UI matches the world.** Rounded panels, bold rounded sans-serif (a freely licensed font, bundled), large touch targets, clear icons, high contrast. Same style for HUD, key hints and on-screen joysticks.

## Technical guardrails
- Three.js built-ins first (`MeshToonMaterial` with a small gradient map, an inverted-hull outline), no heavy post-processing.
- Must hold 60 fps on a mid-range phone; keep draw calls and texture sizes small, and test with a throttled device profile.
- All colors, outline width and band count live in one theme module so the look can change in one place.
- Every asset is created in this repo (procedural or hand-built) under the project license.

## Sky, grass and shadows ([#41](https://github.com/LukasReindlGit/drone-simulator/issues/41))
- **Sky:** the gradient dome has a flat toon sun disc with a soft glow, in the direction of the directional light (`SUN` in `theme.ts`); the clouds drift (one turn about the pad per hour) and the fog is the horizon colour.
- **Grass:** one 256 px tile drawn at start-up (`grassPixels` in `graphics.ts`: the grass colour, soft patches of the dark and light green, tiny tufts, a few flowers; every shape wraps, so it tiles), 10 m per tile, with mipmaps and anisotropic filtering. The pad, the path and the pond are decals above it and stay flat colours.
- **Shadows (quality "high"):** a 2048 px directional-light shadow map (PCF, soft edge) from the aircraft and the scenery onto the ground and the scenery. The shadow camera (72 m square) follows the point where the aircraft's shadow falls, moved in whole shadow-map texels so the edges do not crawl. The shadow is tinted by the hemisphere light, never black. Outline hulls neither cast nor receive.
- **Quality switch:** "Graphics: high / low" (bottom right, "Gfx" on a phone), remembered in `localStorage`; default high, low on a coarse-pointer device. "Low" has no shadow map and shows the blob under the aircraft instead; the grass texture stays (it costs little).
- All numbers are in `theme.ts` (`SUN`, `GRASS_TEXTURE`, `SHADOWS`, `GRAPHICS`, palette). `packages/host/src/graphics-browser.test.ts` (run by `scripts/web-e2e.sh`) checks the default, the switch, that the choice is remembered, and prints the frame rates. Those are software rendering (SwiftShader) on a shared, loaded machine: they compare high with low and say nothing about a phone's GPU, which has **not** been measured. Screenshots: `docs/img/graphics-high-pad.png`, `graphics-low-pad.png`, `graphics-phone-high.png`, `graphics-phone-low.png`.
