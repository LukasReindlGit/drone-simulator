import type { AeroTables } from "@drone-sim/design";
import { type SimModel, thrustInAxialFlowN } from "@drone-sim/physics";
import { describe, expect, test } from "vitest";
import { commandForThrust, fixedWing, levelFlight, rotorThrustN } from "./fixed-wing.js";

/**
 * Tables over a small grid, the same at every sideslip and airspeed: C_L = 0.08 per degree up to
 * ±10° (C_L,max 0.8), 0.6 at ±20°, 0 at ±90°; C_D = 0.05 everywhere. S = 0.1 m².
 */
function tables(): AeroTables {
  const alphaDeg = [-90, -20, -10, 0, 10, 20, 90];
  const cl = (a: number) => {
    const m = Math.abs(a);
    const s = Math.sign(a);
    return m <= 10 ? 0.08 * a : m <= 20 ? s * 0.6 : (s * 0.6 * (90 - m)) / 70;
  };
  const grid = { alphaDeg, betaDeg: [-20, 0, 20], airspeedMps: [10, 20] };
  const sample = (f: (a: number) => number) =>
    grid.airspeedMps.map(() => grid.betaDeg.map(() => alphaDeg.map(f)));
  return {
    format: "drone-sim/aero-tables",
    version: 1,
    level: "quick",
    solver: "test",
    inputHash: "test",
    reference: { pointBody: [0, 0, 0], areaM2: 0.1, chordM: 0.1, spanM: 0.5 },
    grid,
    coefficients: {
      CL: sample(cl),
      CD: sample(() => 0.05),
      CY: sample(() => 0),
      Cl: sample(() => 0),
      Cm: sample(() => 0),
      Cn: sample(() => 0),
    },
  };
}

/** Four rotors along body x, linear thrust up to `fullN` at command 1, 0.1 m propellers. */
function model(fullN = 10): SimModel {
  const rotor = (i: number): SimModel["rotors"][number] => ({
    actuatorId: `motor${i}`,
    positionBody: [0, 0, 0],
    thrustAxisBody: [1, 0, 0],
    spin: 1,
    propDiameterM: 0.1,
    thrustCurveN: [
      [0, 0],
      [1, fullN],
    ],
    torqueCurveNm: [
      [0, 0],
      [1, 0.1],
    ],
    currentCurveA: [
      [0, 0],
      [1, 10],
    ],
  });
  return {
    massKg: 1,
    cgBody: [0, 0, 0],
    inertiaBody: [
      [0.01, 0, 0],
      [0, 0.01, 0],
      [0, 0, 0.01],
    ],
    rotors: [1, 2, 3, 4].map(rotor),
    contacts: [],
    battery: {
      capacityAh: 1,
      openCircuitVoltageV: [
        [0, 14],
        [1, 16],
      ],
      internalResistanceOhm: 0.04,
    },
    aero: { tables: tables(), panelAreaM2: 0.1, washed: [] },
  };
}

// Hand calculations with W = 1 kg · 10 m/s² = 10 N and ρ = 1.25 kg/m³.
const G = 10;
const RHO = 1.25;

describe("levelFlight: T·cos α = D, L + T·sin α = W", () => {
  test("20 m/s: q·S = 25 N, 0.08·α + 0.05·tan α = 0.4 gives α = 4.946°", () => {
    const f = levelFlight(model(), 20, G, RHO);
    expect(f?.alphaDeg).toBeCloseTo(4.945914, 5);
    // D = 25 · 0.05 = 1.25 N, T = D / cos α = 1.254672 N, L = 25 · 0.08 · α = 9.89 N
    expect(f?.dragN).toBeCloseTo(1.25, 9);
    expect(f?.thrustN).toBeCloseTo(1.254672, 5);
    expect(f?.liftN).toBeCloseTo(25 * 0.08 * 4.945914, 4);
    // The balance across the flight path closes: L + T·sin α = W.
    const a = ((f?.alphaDeg ?? 0) * Math.PI) / 180;
    expect((f?.liftN ?? 0) + (f?.thrustN ?? 0) * Math.sin(a)).toBeCloseTo(10, 6);
  });

  test("below the stall: 10 m/s needs C_L 1.6 > 0.8, no level flight", () => {
    expect(levelFlight(model(), 10, G, RHO)).toBeUndefined();
  });

  test("a model without tables throws", () => {
    const { aero: _, ...withoutTables } = model();
    expect(() => levelFlight(withoutTables, 20)).toThrow(/no aero tables/);
  });
});

describe("rotorThrustN and commandForThrust", () => {
  test("static: four rotors at command 0.5 give 4 · 5 N; 8 N needs command 0.2", () => {
    expect(rotorThrustN(model(), 0.5, 0, RHO)).toBeCloseTo(20, 12);
    expect(commandForThrust(model(), 8, 0, RHO)).toBeCloseTo(0.2, 9);
  });

  test("in axial flow each rotor's static thrust falls by momentum theory", () => {
    const area = Math.PI * 0.05 * 0.05;
    expect(rotorThrustN(model(), 0.5, 15, RHO)).toBeCloseTo(
      4 * thrustInAxialFlowN(5, area, RHO, 15),
      9,
    );
  });

  test("more than full command gives: throws", () => {
    expect(() => commandForThrust(model(), 41, 0, RHO)).toThrow(/cannot give/);
  });
});

describe("fixedWing", () => {
  const identity = (c: number) => c;

  test("airspeeds from the stall speed, cruise at the least thrust inside them, trim throttle", () => {
    const fw = fixedWing(model(), identity, 1, G, RHO);
    // V_s = √(2 · 10 / (1.25 · 0.1 · 0.8)) = √200 = 14.14 m/s
    expect(fw.stallMps).toBeCloseTo(Math.sqrt(200), 9);
    // AIRSPEED_MIN = ⌈1.2 · 14.14⌉ = ⌈16.97⌉ = 17; AIRSPEED_MAX = ⌈1.5 · 17⌉ = ⌈25.5⌉ = 26
    expect(fw.airspeedMin).toBe(17);
    expect(fw.airspeedMax).toBe(26);
    // With a constant C_D the drag only grows with V: the least thrust is just above the stall,
    // so the cruise is held at AIRSPEED_MIN.
    expect(fw.bestGlideMps).toBeLessThan(15);
    expect(fw.airspeedCruise).toBe(17);
    // At 17 m/s: q·S = 18.0625 N, α = 6.845°, D = 0.903125 N, T = D / cos α = 0.909609 N.
    expect(fw.cruise.alphaDeg).toBeCloseTo(6.845386, 5);
    expect(fw.cruise.thrustN).toBeCloseTo(0.909609, 5);
    // The rotors give that thrust at the cruise command with V·cos α along their axes...
    const axial = 17 * Math.cos((fw.cruise.alphaDeg * Math.PI) / 180);
    expect(rotorThrustN(model(), fw.cruiseCommand, axial, RHO)).toBeCloseTo(0.909609, 5);
    // ...and TRIM_THROTTLE is that command through the motor model, in percent.
    expect(fw.trimThrottlePct).toBe(Math.round(100 * fw.cruiseCommand));
    expect(fw.fullThrottleMps).toBeGreaterThan(26);
  });

  test("rotors too weak for AIRSPEED_MAX at full throttle: throws", () => {
    // 1 N static per rotor: at 26 m/s each gives well under the 2.1 N / 4 the drag needs.
    expect(() => fixedWing(model(1), identity, 1, G, RHO)).toThrow(/AIRSPEED_MAX would be 26/);
  });

  test("rotors that cannot hold level flight at all: throws", () => {
    expect(() => fixedWing(model(0.01), identity, 1, G, RHO)).toThrow(/cannot hold level flight/);
  });
});
