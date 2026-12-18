import { describe, expect, test } from "vitest";
import { compileAircraft } from "./compile.js";
import {
  slipstreamRadiusM,
  slipstreamVelocityRatio,
  washedAreas,
  wingAreaM2,
} from "./prop-wash.js";
import type { Rotor, Vec3 } from "./sim-model.js";
import { loadAircraft, type Wing } from "./templates.js";

/** A flat rectangular wing in the body x-y plane: leading edge at x = le, chord c, from y0 to y1. */
function flatWing(le: number, chord: number, y0: number, y1: number): Wing {
  return {
    id: "w",
    rootLeadingEdge: [le, y0, 0],
    rootTrailingEdge: [le - chord, y0, 0],
    tipLeadingEdge: [le, y1, 0],
    tipTrailingEdge: [le - chord, y1, 0],
  };
}

/** A rotor at `positionBody` pulling along body +x, 10 cm propeller. */
function rotor(positionBody: Vec3, propDiameterM: number | null = 0.1): Rotor {
  return {
    actuatorId: "motor1",
    positionBody,
    thrustAxisBody: [1, 0, 0],
    spin: 1,
    thrustCurveN: [
      [0, 0],
      [1, 5],
    ],
    torqueCurveNm: [
      [0, 0],
      [1, 0.05],
    ],
    currentCurveA: [
      [0, 0],
      [1, 10],
    ],
    ...(propDiameterM === null ? {} : { propDiameterM }),
  };
}

describe("slipstream of a disc (vortex cylinder, continuity)", () => {
  test("velocity ratio: 1 at the disc, 1.6 at x = 3R/4, towards 2 far behind", () => {
    // x = 0.0375, R = 0.05: √(x² + R²) = 0.0625, x/0.0625 = 0.6.
    expect(slipstreamVelocityRatio(0, 0.05)).toBe(1);
    expect(slipstreamVelocityRatio(0.0375, 0.05)).toBeCloseTo(1.6, 12);
    expect(slipstreamVelocityRatio(1000, 0.05)).toBeCloseTo(2, 6);
    expect(slipstreamVelocityRatio(-0.1, 0.05)).toBe(1);
  });

  test("radius: R at the disc, R/√1.6 at x = 3R/4, towards R/√2 far behind", () => {
    expect(slipstreamRadiusM(0, 0.05)).toBe(0.05);
    expect(slipstreamRadiusM(0.0375, 0.05)).toBeCloseTo(0.05 / Math.sqrt(1.6), 12);
    expect(slipstreamRadiusM(1000, 0.05)).toBeCloseTo(0.05 / Math.SQRT2, 6);
  });
});

describe("wingAreaM2", () => {
  test("a rectangle and a trapezoid", () => {
    // 0.2 × 0.05 = 0.01; trapezoid root 0.1, tip 0.06 over 0.3 span: 0.3·0.08 = 0.024.
    const trapezoid: Wing = {
      id: "t",
      rootLeadingEdge: [0, 0, 0],
      rootTrailingEdge: [-0.1, 0, 0],
      tipLeadingEdge: [-0.02, 0.3, 0],
      tipTrailingEdge: [-0.08, 0.3, 0],
    };
    expect(wingAreaM2([flatWing(0, 0.05, -0.1, 0.1)])).toBeCloseTo(0.01, 12);
    expect(wingAreaM2([trapezoid])).toBeCloseTo(0.024, 12);
    expect(wingAreaM2([flatWing(0, 0.05, -0.1, 0.1), trapezoid])).toBeCloseTo(0.034, 12);
  });
});

describe("washedAreas", () => {
  test("a thin strip 3R/4 behind the disc: the slipstream's width there times the chord", () => {
    // Chord 1 mm centred 37.5 mm behind the disc: width 2·R_s = 2·0.05/√1.6 = 0.079057 m, area
    // 0.079057 · 0.001 = 7.9057e-5 m², centroid on the axis, velocity ratio 1.6.
    const wing = flatWing(-0.037, 0.001, -0.2, 0.2);
    const [w] = washedAreas([wing], [rotor([0, 0, 0])]);
    expect(w).toBeDefined();
    if (w === undefined) return;
    expect(w.rotor).toBe(0);
    expect(w.areaM2).toBeGreaterThan(7.9057e-5 * 0.99);
    expect(w.areaM2).toBeLessThan(7.9057e-5 * 1.01);
    expect(w.distanceM).toBeCloseTo(0.0375, 6);
    expect(w.velocityRatio).toBeCloseTo(1.6, 4);
    expect(w.centroidBody[0]).toBeCloseTo(-0.0375, 6);
    expect(w.centroidBody[1]).toBeCloseTo(0, 6);
    expect(w.centroidBody[2]).toBe(0);
  });

  test("a motor at the wing tip washes half the slipstream's width", () => {
    // The wing ends at the axis (y = 0): half of 7.9057e-5 m², centroid at y = -4R_s/(3π)·... the
    // strip is a straight band, so its centroid is at y = -R_s/2 = -0.019764.
    const wing = flatWing(-0.037, 0.001, -0.2, 0);
    const [w] = washedAreas([wing], [rotor([0, 0, 0])]);
    expect(w?.areaM2).toBeGreaterThan(3.9528e-5 * 0.99);
    expect(w?.areaM2).toBeLessThan(3.9528e-5 * 1.01);
    expect(w?.centroidBody[1]).toBeCloseTo(-0.05 / Math.sqrt(1.6) / 2, 3);
  });

  test("nothing ahead of the disc, beside the slipstream, or without a propeller diameter", () => {
    const ahead = flatWing(0.1, 0.05, -0.2, 0.2);
    const besides = flatWing(-0.01, 0.05, 0.06, 0.3);
    expect(washedAreas([ahead, besides], [rotor([0, 0, 0])])).toEqual([]);
    expect(washedAreas([flatWing(-0.01, 0.05, -0.2, 0.2)], [rotor([0, 0, 0], null)])).toEqual([]);
  });

  test("a wing plane more than a radius off the axis is outside", () => {
    const below = flatWing(-0.01, 0.05, -0.2, 0.2);
    expect(washedAreas([below], [rotor([0, 0, -0.06])])).toEqual([]);
    expect(washedAreas([below], [rotor([0, 0, -0.04])])).toHaveLength(1);
  });

  test("the example: each tail motor washes the outer end of its own tail arm, not the main X", () => {
    const loaded = loadAircraft(EXAMPLE);
    // Only the geometry: the compiled rotors and the skeleton's wings, as compileAircraft does with
    // tables (the tables themselves play no part in it).
    const model = compileAircraft(loaded).model;
    const washed = washedAreas(loaded.skeleton.wings, model.rotors);
    expect(washed.map((w) => w.rotor)).toEqual([0, 1, 2, 3]);
    for (const w of washed) {
      const r = model.rotors[w.rotor];
      if (r === undefined) throw new Error("rotor");
      // The tail arm runs from the body (r = 0.06) to the tip (r = 0.13) with the motor at the tip:
      // the slipstream (R = 0.0508, a little less behind the disc) covers its outer ≈ 0.05 m of the
      // 0.06 m chord, so about 0.05 · 0.06 = 0.003 m², minus the contraction.
      expect(w.areaM2).toBeGreaterThan(0.0025);
      expect(w.areaM2).toBeLessThan(0.0031);
      // On the motor's own arm: the centroid lies towards the motor from the body axis.
      const radial = Math.hypot(w.centroidBody[1], w.centroidBody[2]);
      expect(radial).toBeGreaterThan(0.08);
      expect(radial).toBeLessThan(0.13);
      expect(Math.sign(w.centroidBody[1])).toBe(Math.sign(r.positionBody[1]));
      expect(Math.sign(w.centroidBody[2])).toBe(Math.sign(r.positionBody[2]));
      // Half the 0.06 m chord behind the disc, on average.
      expect(w.distanceM).toBeCloseTo(0.03, 2);
    }
    // All eight panels: four main (span 0.19 each, chords 0.12 and 0.07) and four tail (0.07 · 0.06).
    expect(wingAreaM2(loaded.skeleton.wings)).toBeCloseTo(4 * 0.19 * 0.095 + 4 * 0.07 * 0.06, 6);
  });
});

const EXAMPLE = `
format: drone-sim/aircraft
version: 1
name: wash-example
skeleton:
  template: x-tail-tailsitter
  params:
    body_length_m: 0.45
    body_diameter_m: 0.12
    wing_span_m: 0.5
    wing_root_chord_m: 0.12
    wing_tip_chord_m: 0.07
    wing_sweep_deg: 20
    wing_x_angle_deg: 90
    wing_position: 0.5
    tail_span_m: 0.26
    tail_chord_m: 0.06
    tail_x_angle_deg: 90
    tail_flap_chord_fraction: 0.35
parts:
  battery:
    kind: battery
    mass_kg: 0.2
    size_m: [0.106, 0.036, 0.025]
    capacity_ah: 1.8
    cells: 4
    nominal_voltage_v: 14.8
    discharge_c: 75
  motor:
    kind: propulsion
    mass_kg: 0.016
    kv_rpm_per_v: 3000
    prop_diameter_m: 0.1016
    test:
      cells: 4
      points:
        - [0.5, 2.7, 5]
        - [1, 8.7, 25]
mounts:
  - { id: bat, part: battery, position_m: [-0.17, 0, 0] }
  - { id: m1, part: motor, slot: motor_1 }
  - { id: m2, part: motor, slot: motor_2 }
  - { id: m3, part: motor, slot: motor_3 }
  - { id: m4, part: motor, slot: motor_4 }
firmware:
  profile: ardupilot-copter-tailsitter
`;
