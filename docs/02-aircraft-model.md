# The aircraft model

The central problem: a mesh is only a shape. It does not know what is a wing, where a motor sits or what anything weighs. But the design should move freely between the simulator and a 3D program.

The answer is **split ownership**. An aircraft has layers, and each layer has one owner.

| Layer | Contains | Edited in | Used for |
|---|---|---|---|
| Skeleton | wings and their dimensions, motor positions and axes, control layout | Simulator | aerodynamics, firmware configuration |
| Parts | chosen motors, props, ESCs, battery, flight controller, GPS, ... | Simulator | mass, thrust, shopping list |
| Mounts | position and orientation of every part in the airframe | Simulator | center of gravity, inertia, printing |
| Skin | outer shape, fillets, looks, print details | Blender | visuals, printed geometry, baked aerodynamics and structure mass |

## Parts catalog
Parts are real products from a small curated catalog with datasheet values (mass, dimensions, thrust curve, capacity). Users can add their own. A finished design therefore implies a shopping list.

## Mounts are first-class
Weight distribution decides whether the aircraft flies, so "where is the battery" is never an afterthought:
- every part has a mount with a position and orientation
- total mass, center of gravity and inertia are derived from parts + mounts + printed structure
- moving a part updates the center of gravity immediately
- mount positions are part of the export, so the printed airframe puts things where the simulation assumed them

## The Blender round trip
1. The simulator sends the skeleton and mounts to Blender as locked reference geometry.
2. The designer models the skin around them.
3. The skin syncs back and is displayed on the aircraft in the simulator.
4. A skeleton change (e.g. longer wings) updates the reference in Blender.

Neither side overwrites the other side's layers.

## Export
- skin geometry
- skeleton
- mounting positions for electronics, battery and other parts

Mount design details, splitting and slicing stay with the designer.
