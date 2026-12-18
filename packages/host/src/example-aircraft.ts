// The example aircraft (examples/x-wing-tailsitter), compiled, and where it stands on the ground:
// what the closed-loop hover test flies (#27).
import { readFileSync } from "node:fs";
import {
  type CompiledAircraft,
  compileAircraft,
  type LoadedAircraft,
  loadAircraft,
  type SimModel,
} from "@drone-sim/design";
import { type InitialState, quatFromAxisAngle } from "@drone-sim/physics";

const EXAMPLE_URL = new URL("../../../examples/x-wing-tailsitter/aircraft.yaml", import.meta.url);

/** Reads examples/x-wing-tailsitter/aircraft.yaml: the aircraft and its skeleton. */
export function loadExampleAircraft(): LoadedAircraft {
  return loadAircraft(readFileSync(EXAMPLE_URL, "utf8"));
}

/** Reads and compiles examples/x-wing-tailsitter/aircraft.yaml. */
export function compileExampleAircraft(): CompiledAircraft {
  return compileAircraft(loadExampleAircraft());
}

/**
 * Height of the CG above flat ground for a tailsitter standing on its gear, nose (body +x) up,
 * springs relaxed, m: the CG's x minus the lowest gear contact's x.
 */
export function tailsitterRestHeightM(model: SimModel): number {
  const gear = model.contacts.filter((c) => c.kind === "gear").map((c) => c.positionBody[0]);
  if (gear.length === 0) throw new RangeError("the model has no gear contacts to stand on");
  return model.cgBody[0] - Math.min(...gear);
}

/** Standing on its tail at the origin: pitched up 90° (nose up), belly facing north. */
export function tailsitterSpawn(model: SimModel): InitialState {
  return {
    positionNed: [0, 0, -tailsitterRestHeightM(model)],
    attitudeNedFrd: quatFromAxisAngle([0, 1, 0], Math.PI / 2),
  };
}
