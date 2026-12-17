# Vision and scope

## Problem
Designing a small aircraft for 3D printing has a slow and expensive feedback loop: print for many hours, assemble, fly, crash, discover that the center of gravity was wrong.

## Goal
Move the first crashes into software. Before printing, the simulator should answer: **is this design flyable?**

"Flyable" means catching gross mistakes:
- center of gravity in the wrong place
- not enough thrust for the weight
- wings too small
- not enough control authority
- fundamentally unstable

Physics within roughly 20-30% of reality is good enough for this.

## Who and what
- Aircraft of about 40-60 cm and 0.5-1.2 kg, 5-7 inch props.
- First airframe: X-wing tailsitter. Later: conventional quads, RC planes, other hybrids.
- Used from a browser, flown with a gamepad.

## Non-goals (for now)
- Predicting exact flight time, stall speed or performance.
- Guaranteeing that PID tunes transfer to the real aircraft.
- Realtime CFD. Aerodynamics are [precalculated per model](08-aerodynamics-and-mass.md).
- Structural analysis (will the wing snap, will it flutter).
- Automatic print preparation (splitting for the bed, joints, slicing).
- Being a game. Flying should be enjoyable, but engineering feedback wins.
