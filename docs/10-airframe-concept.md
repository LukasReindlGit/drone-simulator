# Airframe concept: long-body X-tail tailsitter

The second aircraft, and the one the project is really about. It replaces the stubby X-wing as the default.

```
        nose (up when standing)
          │
        ┌─┴─┐
        │   │
   ─────┤   ├─────   main wings, half way up the body
        │   │
        │   │        long fuselage
        │   │
        └─┬─┘
       ╲  │  ╱
        ╲ │ ╱        four arms in an X, each with a small flap
        ╱ │ ╲        and a motor + propeller at its tip
       ╱  │  ╲
      (M)   (M)
```

## What it does
1. **Starts standing on its tail** (the X arms are the landing legs), like a rocket.
2. **Hovers and flies like a quadcopter** on the four motors.
3. **Tips forward** into level flight and **flies like a plane** on its wings, with the motors pushing.
4. **Tips back up** to hover and land.

## Parts
| Part | Notes |
|---|---|
| Long fuselage | About three times as long as it is wide. Holds battery and electronics. Its length sets the center of gravity and the inertia |
| Main wings | Straight, mid-body (half way up the length), fixed |
| X-tail | Four arms at 45 degrees, in an X. Each has a motor + propeller at the tip and a small movable flap on the arm |
| Control | In hover: differential motor thrust (as a quadcopter). In plane flight: flaps plus differential thrust |

## Decisions
- **Control surfaces: yes** (answers open question #21): the small flaps on the X arms. Motors alone were considered too weak in forward flight.
- Proportions are parameters of the skeleton template, not fixed numbers. Starting values are chosen for the 40-60 cm, 0.5-1.2 kg class.
- The stubby X-wing template stays available as a simple test aircraft.

## Order of work
1. The new airframe: look, mass layout, hovering on four motors.
2. Aerodynamics of the wings (quick bake), used in flight.
3. Flaps as controllable parts, with their own forces.
4. Transition: hover to plane flight and back, flown by scripted test first.
5. Beginner mode gets a "Fly like a plane" button.

## Risks, honestly
- **Transition is the hard part.** ArduPilot supports tailsitters, but getting a particular airframe to tip over and back stably is tuning work that can take many attempts. If it will not work with the firmware's own tailsitter logic, we stop and decide together.
- Aerodynamics at the angles in between (nose-up flying, stall) are the least reliable region of every method.
