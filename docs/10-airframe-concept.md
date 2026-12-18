# Airframe concept: long-body double-X tailsitter

The second aircraft, and the one the project is really about. It replaces the stubby X-wing as the default.

```
           nose (up when standing)
              │
       ╲      │      ╱
        ╲   ┌─┴─┐   ╱        main wings: a big X,
         ╲  │   │  ╱         half way up the body
          ╲ │   │ ╱
           ╲│   │╱
           ╱│   │╲
          ╱ │   │ ╲
         ╱  │   │  ╲
            │   │            long fuselage
            │   │
        (M)╲│   │╱(M)        tail: a smaller X, each arm with a
            ╲   ╱            small flap and a motor + propeller
            ╱   ╲            at its tip
        (M)╱│   │╲(M)
```

Both sets of wings are X-shaped: four panels at 45 degrees around the body, two pointing up and out and two down and out when seen along the flight direction.

## What it does
1. **Starts standing on its tail** (the tail X arms are the landing legs), like a rocket.
2. **Hovers and flies like a quadcopter** on the four motors.
3. **Tips forward** into level flight and **flies like a plane** on its wings, with the motors pushing.
4. **Tips back up** to hover and land.

## Parts
| Part | Notes |
|---|---|
| Long fuselage | About three times as long as it is wide. Holds battery and electronics. Its length sets the center of gravity and the inertia |
| Main wings | An **X**: four fixed panels at 45 degrees, half way up the length. In plane flight the two upper panels and the two lower panels each give lift, and the X shape gives equal stability in roll and pitch |
| Tail X | A smaller **X**: four arms at 45 degrees at the bottom. Each has a motor + propeller at the tip and a small movable flap on the arm |
| Control | In hover: differential motor thrust (as a quadcopter). In plane flight: flaps plus differential thrust |

## Decisions
- **Control surfaces: yes** (answers open question #21): the small flaps on the tail X arms. The main X wings are fixed.
- Proportions are parameters of the skeleton template, not fixed numbers (X angle, span, chord, position along the body, for both X's). Starting values are chosen for the 40-60 cm, 0.5-1.2 kg class.
- The stubby X-wing template stays available as a simple test aircraft.

## Order of work
1. The new airframe: look, mass layout, hovering on four motors.
2. Aerodynamics of the wings (quick bake), used in flight.
3. Flaps as controllable parts, with their own forces.
4. Transition: hover to plane flight and back, flown by scripted test first.
5. Beginner mode gets a "Fly like a plane" button.

## Risks, honestly
- **Transition is the hard part.** ArduPilot supports tailsitters, but getting a particular airframe to tip over and back stably is tuning work that can take many attempts. If it will not work with the firmware's own tailsitter logic, we stop and decide together.
- **An X-shaped main wing is unusual.** The standard wing tools (airfoil polars plus a vortex lattice, #14) handle panels at an angle, but the panels near the body and the tail X sit in each other's flow, and that interference is not captured well. Treat the early numbers as rough until a CFD bake and a real print can be compared.
- Aerodynamics at the angles in between (nose-up flying, stall) are the least reliable region of every method.
