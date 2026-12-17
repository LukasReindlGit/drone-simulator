// The example aircraft compiles into a SimModel that physics accepts and whose motors sit where
// ArduPilot's quad X tailsitter expects them.
import { readFileSync } from "node:fs";
import { compileAircraft, loadAircraft } from "@drone-sim/design";
import { checkQuadXTailsitter } from "@drone-sim/firmware-ardupilot";
import { checkSimModel } from "@drone-sim/physics";
import { expect, test } from "vitest";

const url = new URL("../../../examples/x-wing-tailsitter/aircraft.yaml", import.meta.url);

test("examples/x-wing-tailsitter compiles into a quad X tailsitter SimModel", () => {
  const { model, warnings } = compileAircraft(loadAircraft(readFileSync(url, "utf8")));
  expect(() => checkSimModel(model)).not.toThrow();
  expect(() => checkQuadXTailsitter(model)).not.toThrow();
  // Parts only (no mass bake yet): 0.178 + 0.02 + 4 · 0.033 = 0.33 kg;
  // x = (0.178 · -0.1 + 0.02 · -0.15 + 0.132 · -0.03) / 0.33 = -0.02476 / 0.33 = -0.075030.
  expect(model.massKg).toBeCloseTo(0.33, 12);
  expect(model.cgBody[0]).toBeCloseTo(-0.07503, 5);
  expect(model.cgBody[1]).toBeCloseTo(0, 12);
  expect(model.cgBody[2]).toBeCloseTo(0, 12);
  expect(warnings).toEqual([]);
});
