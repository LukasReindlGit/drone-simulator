// The example aircraft (examples/x-tail-tailsitter, the long-body double-X tailsitter of
// docs/10-airframe-concept.md), compiled, and where it stands on the ground: what scripts/fly.sh
// and the closed-loop hover test fly (#27, #34). The stubby X-wing (examples/x-wing-tailsitter)
// stays loadable as a simple test aircraft.
import { readFileSync } from "node:fs";
import {
  type CompiledAircraft,
  compileAircraft,
  type LoadedAircraft,
  loadAircraft,
  type SimModel,
} from "@drone-sim/design";
import { type InitialState, quatFromAxisAngle } from "@drone-sim/physics";

/** The example aircraft: directories under examples/, each named like the aircraft in it. */
export type ExampleName = "x-tail-tailsitter" | "x-wing-tailsitter";

/** The default example: the aircraft fly.sh and the SITL tests fly. */
export const DEFAULT_EXAMPLE: ExampleName = "x-tail-tailsitter";

const exampleUrl = (name: ExampleName) =>
  new URL(`../../../examples/${name}/aircraft.yaml`, import.meta.url);

/** Reads examples/<name>/aircraft.yaml (the default example unless named): the aircraft and its skeleton. */
export function loadExampleAircraft(name: ExampleName = DEFAULT_EXAMPLE): LoadedAircraft {
  return loadAircraft(readFileSync(exampleUrl(name), "utf8"));
}

/** Reads and compiles examples/<name>/aircraft.yaml (the default example unless named). */
export function compileExampleAircraft(name: ExampleName = DEFAULT_EXAMPLE): CompiledAircraft {
  return compileAircraft(loadExampleAircraft(name));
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
