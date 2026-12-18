import { expect, test } from "vitest";
import { drain, terminalVoltage } from "./battery.js";
import { BATTERY } from "./test-models.js";

test("terminal voltage U_OC(SoC) - I·R, by hand", () => {
  // SoC 0.5 lies between (0.1, 14.4 V) and (0.9, 16.2 V): 14.4 + 1.8·0.4/0.8 = 15.3 V.
  // 10 A through 0.04 Ω drops 0.4 V: 14.9 V.
  expect(terminalVoltage(BATTERY, 0.5, 0)).toBeCloseTo(15.3, 12);
  expect(terminalVoltage(BATTERY, 0.5, 10)).toBeCloseTo(14.9, 12);
});

test("coulomb counting, by hand", () => {
  // 10 A for 36 s from 1.5 Ah: 360 C of 5400 C, so SoC drops by 1/15.
  expect(drain(BATTERY, 1, 10, 36)).toBeCloseTo(1 - 1 / 15, 12);
  // No current, no change.
  expect(drain(BATTERY, 0.7, 0, 100)).toBe(0.7);
});

test("the state of charge stops at empty", () => {
  expect(drain(BATTERY, 0.001, 100, 3600)).toBe(0);
});
