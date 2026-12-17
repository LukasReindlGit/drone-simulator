# Drone Simulator

Design small drones, RC planes and hybrids, fly them virtually with a real open-source flight controller, and only then 3D print them.

**Status:** concept phase. Documentation only, no code yet.

## The idea in one minute

1. Build an aircraft in the browser from a parametric skeleton and real parts (motors, props, batteries, electronics).
2. Shape its skin in Blender, and sync it back.
3. Fly it with a gamepad, controlled by real ArduPilot firmware running in SITL.
4. Export skin, skeleton and mounting positions for printing.

The first aircraft is an **X-wing tailsitter**: four props, takes off like a quadcopter, tips over and cruises on its wings (similar in shape to the Helsing HX-2).

## Documentation

- [Vision and scope](docs/01-vision.md)
- [The aircraft model: skeleton, skin, parts](docs/02-aircraft-model.md)
- [Simulation concept](docs/03-simulation.md)
- [Roadmap and the vertical slice](docs/04-roadmap.md)
- [Decision log](docs/05-decisions.md)
- [Open questions](docs/06-open-questions.md)
- [Software architecture](docs/07-architecture.md)
- [Aerodynamics and mass properties](docs/08-aerodynamics-and-mass.md)
