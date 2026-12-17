# Decision log

Decisions from the initial concept session, 2026-12-17.

| Question | Decision | Alternatives considered | Why |
|---|---|---|---|
| What should the sim prove? | The design is flyable | Accurate prediction; a game; firmware testing only | Catches the expensive mistakes at a feasible scope |
| How is an aircraft described? | Parametric skeleton + free skin, split ownership | CAD as master; sim as master; code-defined; free mesh round trip | Keeps physics meaningful and still allows free modeling |
| First airframe | X-wing tailsitter | Plain quad; plain plane | It is the aircraft that motivates the project |
| 3D program | Blender | FreeCAD, Fusion 360, Onshape | Open source, scriptable, good at organic shapes |
| Flight controller | ArduPilot | PX4, Betaflight, INAV | Built-in tailsitter support and SITL with external physics |
| Where does it run? | Browser app | Inside Blender; Godot; Gazebo | Builder and flight view in one place, no install for the UI |
| Primary input | Gamepad | RC radio; missions; keyboard | Low barrier; USB radios usually appear as gamepads |
| Where do parts come from? | Catalog of real parts | Generic sliders; own inventory only | A flyable design should also be a buyable one |
| Size class | 40-60 cm, 0.5-1.2 kg | Sub-250 g; 80 cm+ | Cheap parts, room for ArduPilot hardware, printable |
| Print scope | Skin + skeleton + mount positions | Print-ready STLs; structural checks | Mount positions matter for weight distribution; the rest can wait |
| First milestone | Vertical slice through all layers | Hover-only; full flight first; Blender first | Proves the whole workflow early |
| Aerodynamics and center of mass | Real, precalculated per model from its geometry | Skeleton-only approximations; skin mass entered by hand | The actual shape and weight distribution should decide how it flies |
