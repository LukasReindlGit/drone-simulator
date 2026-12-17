# Open questions

Not decided yet. Listed roughly by how much they could hurt.

1. **Is ArduPilot's tailsitter support a good fit for an X-wing with no control surfaces?** Control by differential thrust only, versus adding elevons, changes both the airframe and the firmware setup. Should be researched before milestone 2.
2. **How is printed mass estimated?** The skin is free-form, but its weight affects the center of gravity. Options: volume x material x infill computed from the synced mesh, manually entered masses per section, or both.
3. **How good can cheap aerodynamics be at 0-90 degrees angle of attack?** Transition lives in exactly the regime where simple wing models are weakest.
4. **Where does the simulation host run?** Locally in Docker or on a remote server. Network latency matters when flying with a gamepad.
5. **Where does catalog data come from?** Motor/prop thrust curves are often missing or optimistic in datasheets.
6. **What is the file format of an aircraft?** Ideally one human-readable, git-friendly description plus mesh files.
7. **How is the Blender sync triggered?** Live connection through an addon, or explicit export/import for the first version.
8. **What does a crash look like?** When does ground contact count as a failure, and does the sim explain why the aircraft crashed?
