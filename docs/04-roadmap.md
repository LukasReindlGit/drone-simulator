# Roadmap

## Milestone 1: the vertical slice
One thin path through every layer, each in its simplest possible form.

1. Open the browser, see an X-wing tailsitter.
2. Change three things: wing span, battery choice, battery position. The center of gravity updates live.
3. Open the skin in Blender, change it, sync it back.
4. Press **Fly**: real ArduPilot SITL, gamepad, take off, hover, land.
5. Export skin + skeleton + mount positions.

**Done when** all five work in one sitting on the same aircraft. A battery moved too far in step 2 should be noticeable in step 4.

## Milestone 2: transition
Tip over from hover, cruise on the wings, come back to hover, land. This brings in real wing aerodynamics.

## Milestone 3: a real builder
Full parts catalog, free placement of mounts, more skeleton parameters, design warnings (CG, thrust-to-weight, control authority), shopping list.

## Milestone 4: more airframes
Conventional quadcopters, fixed-wing planes, other hybrids.

## Milestone 5: reality check
Print one design, fly it, compare with the simulation, and adjust the physics where it was misleading.
