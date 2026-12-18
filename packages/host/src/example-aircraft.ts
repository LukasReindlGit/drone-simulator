// The example aircraft (examples/x-tail-tailsitter, the long-body double-X tailsitter of
// docs/10-airframe-concept.md), compiled, and where it stands on the ground: what scripts/fly.sh
// and the closed-loop hover test fly (#27, #34). The stubby X-wing (examples/x-wing-tailsitter)
// stays loadable as a simple test aircraft.
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { fileURLToPath } from "node:url";
import {
  type CompiledAircraft,
  type CompileOptions,
  compileAircraft,
  type LoadedAircraft,
  loadAircraft,
  type SimModel,
} from "@drone-sim/design";
import { type InitialState, quatFromAxisAngle } from "@drone-sim/physics";
import { type AeroBake, findAeroBake } from "./aero-bake.js";

/** The example aircraft: directories under examples/, each named like the aircraft in it. */
export type ExampleName = "x-tail-tailsitter" | "x-wing-tailsitter";

/** The default example: the aircraft fly.sh and the SITL tests fly. */
export const DEFAULT_EXAMPLE: ExampleName = "x-tail-tailsitter";

/** The example's directory, examples/<name>: its aircraft.yaml and its baked/ tables. */
export function exampleDir(name: ExampleName = DEFAULT_EXAMPLE): string {
  return fileURLToPath(new URL(`../../../examples/${name}`, import.meta.url));
}

/** Reads examples/<name>/aircraft.yaml (the default example unless named): the aircraft and its skeleton. */
export function loadExampleAircraft(name: ExampleName = DEFAULT_EXAMPLE): LoadedAircraft {
  return loadAircraft(readFileSync(join(exampleDir(name), "aircraft.yaml"), "utf8"));
}

/**
 * Reads and compiles examples/<name>/aircraft.yaml (the default example unless named). Without
 * aerodynamics unless the options carry aero tables (`findAeroBake`): a test that flies the bake
 * asks for it, so the unit tests do not depend on what happens to be in the git-ignored baked/.
 */
export function compileExampleAircraft(
  name: ExampleName = DEFAULT_EXAMPLE,
  options: CompileOptions = {},
): CompiledAircraft {
  return compileAircraft(loadExampleAircraft(name), options);
}

/** The example's aero bake (`findAeroBake` on examples/<name>/baked). */
export function findExampleAeroBake(name: ExampleName = DEFAULT_EXAMPLE): AeroBake {
  return findAeroBake(exampleDir(name), loadExampleAircraft(name).skeleton);
}

/**
 * The default example compiled with its current aero bake: what fly.sh and the SITL tests fly, and
 * what the checked-in parameter file is written for (the profile derives the fixed-wing parameters
 * from the tables, #36). Throws if the bake is missing or stale: run
 * `scripts/aero-bake.sh examples/x-tail-tailsitter` (the SITL scripts do).
 */
export function compileBakedExample(): CompiledAircraft {
  const bake = findExampleAeroBake();
  if (bake.status !== "current") {
    throw new Error(
      `examples/${DEFAULT_EXAMPLE}: no current aero bake (${bake.status}); run scripts/aero-bake.sh examples/${DEFAULT_EXAMPLE}`,
    );
  }
  return compileExampleAircraft(DEFAULT_EXAMPLE, { aero: bake.tables });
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
