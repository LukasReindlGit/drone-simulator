# Open questions

Not decided yet. Listed roughly by how much they could hurt.

1. **Is ArduPilot's tailsitter support a good fit for an X-wing with no control surfaces?** Control by differential thrust only, versus adding elevons, changes both the airframe and the firmware setup. Should be researched before milestone 2.
2. **How accurate is the computed printed mass?** It is [baked from mesh + print settings](08-aerodynamics-and-mass.md). Needs checking against a sliced and weighed print.
3. **How good are the baked aerodynamics at 0-90 degrees angle of attack, and what does a full CFD bake cost?** Transition lives in exactly the regime where all methods are weakest.
4. **Where does the simulation host run?** Locally in Docker or on a remote server. Network latency matters when flying with a gamepad.
5. **Where does catalog data come from?** Motor/prop thrust curves are often missing or optimistic in datasheets.
6. **What is the file format of an aircraft?** Ideally one human-readable, git-friendly description plus mesh files.
7. **How is the Blender sync triggered?** Live connection through an addon, or explicit export/import for the first version.
8. **What does a crash look like?** When does ground contact count as a failure, and does the sim explain why the aircraft crashed?
