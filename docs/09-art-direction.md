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
