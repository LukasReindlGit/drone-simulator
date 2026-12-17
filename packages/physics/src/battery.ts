// Simple battery: an open-circuit voltage that depends on the state of charge, behind a constant
// internal resistance (the "Rint" equivalent circuit), drained by coulomb counting.
// Source: He, Xiong, Fan, "Evaluation of Lithium-Ion Battery Equivalent Circuit Models for State
// of Charge Estimation by an Experimental Approach", Energies 4 (2011) 582-598: the Rint model
// (U_L = U_OC - I·R_0) and coulomb counting (SoC rate = -I / C_n).
// Named approximations: no RC polarisation branches (no voltage recovery transient), and the
// resistance does not change with temperature or state of charge.
import type { BatteryModel } from "@drone-sim/design";
import { checkCurve, interpolate } from "./curve.js";

export interface BatteryState {
  /** 0 (empty) .. 1 (full). */
  stateOfCharge: number;
  /** Terminal voltage in V. */
  voltageV: number;
  /** Current drawn from the pack in A, positive when discharging. */
  currentA: number;
}

const SECONDS_PER_HOUR = 3600;

/** Terminal voltage U_L = U_OC(SoC) - I·R_0. */
export function terminalVoltage(battery: BatteryModel, stateOfCharge: number, currentA: number) {
  return (
    interpolate(battery.openCircuitVoltageV, stateOfCharge) -
    currentA * battery.internalResistanceOhm
  );
}

/**
 * State of charge after drawing `currentA` for `dtS`: SoC - I·dt / (3600·C_Ah), never below 0.
 * Exact for a current that is constant over the step, which it is here: the motor currents depend
 * only on the commands, and those are held for the step.
 */
export function drain(
  battery: BatteryModel,
  stateOfCharge: number,
  currentA: number,
  dtS: number,
): number {
  const next = stateOfCharge - (currentA * dtS) / (SECONDS_PER_HOUR * battery.capacityAh);
  return Math.max(0, next);
}

export function batteryState(
  battery: BatteryModel,
  stateOfCharge: number,
  currentA: number,
): BatteryState {
  return {
    stateOfCharge,
    voltageV: terminalVoltage(battery, stateOfCharge, currentA),
    currentA,
  };
}

export function checkBattery(battery: BatteryModel, path: string): void {
  if (!(battery.capacityAh > 0 && Number.isFinite(battery.capacityAh))) {
    throw new RangeError(`${path}.capacityAh: must be positive and finite`);
  }
  if (!(battery.internalResistanceOhm >= 0 && Number.isFinite(battery.internalResistanceOhm))) {
    throw new RangeError(`${path}.internalResistanceOhm: must not be negative or infinite`);
  }
  checkCurve(battery.openCircuitVoltageV, `${path}.openCircuitVoltageV`);
}
