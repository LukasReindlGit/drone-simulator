# Simulation concept

## Three pieces

```
  Browser                 Simulation host
+-------------+        +------------------+        +----------------+
| builder     | design |  physics         | sensors| ArduPilot SITL |
| 3D view     |------->|  forces, motion, |------->| (real firmware)|
| gamepad     | sticks |  ground contact  |<-------|                |
|             |<-------|                  | motor  |                |
+-------------+  state +------------------+ outputs+----------------+
```

- **ArduPilot SITL** is the unmodified flight controller, running as software. It reads simulated sensors and pilot input and outputs motor commands. ArduPilot already supports tailsitters (QuadPlane) and offers a JSON interface for external physics engines.
- **Physics** is ours. It turns motor commands into forces, using the aircraft's parts, mounts and skeleton, and reports the resulting motion back.
- **Browser** is where the user builds, sees and flies.
- **Blender** sits outside this loop and connects only to exchange design data.

Stick input goes to ArduPilot, never directly to the physics. What you feel is always the firmware flying your design.

## Physics fidelity, in stages
1. **Hover:** rigid body, mass and inertia from the mounts, motor/prop thrust and torque, battery, gravity, simple drag, ground contact.
2. **Forward flight:** lift and drag per wing from the skeleton, including stall and the very high angles of attack a tailsitter passes through, plus prop wash over the wings.
3. **Refinement:** wind, gusts, voltage sag, sensor noise, failures.

## What the skin does and does not do
Aerodynamics and structure mass are precalculated per model from its geometry. A quick bake uses the skeleton while iterating, a full bake uses the actual skin, so reshaping the body in Blender does change how the aircraft flies. See [aerodynamics and mass properties](08-aerodynamics-and-mass.md).
