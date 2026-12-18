// Rotor curves from a propulsion part's published static test: thrust, propeller torque and
// battery current over the motor command 0..1. Only the test's own numbers and the motor's Kv go
// in; every step that fills a gap is named below. No I/O.
import { type Aircraft, AircraftFileError } from "@drone-sim/aircraft";
import type { Curve } from "./sim-model.js";

type Propulsion = Extract<Aircraft["parts"][string], { kind: "propulsion" }>;

export interface RotorCurves {
  thrustCurveN: Curve;
  torqueCurveNm: Curve;
  currentCurveA: Curve;
}

/**
 * Shape of the thrust curve when the test has a single point: T/T₁ = f(c)/f(c₁) with
 * f(c) = (1 - e)·c + e·c², e = 0.65. That is ArduPilot's thrust model (MOT_THST_EXPO default,
 * AP_Motors_Thrust_Linearization.cpp), applied over the whole command 0..1 instead of between
 * SPIN_MIN and SPIN_MAX. Named approximation: one published point does not give the shape.
 */
export const SINGLE_POINT_THRUST_EXPO = 0.65;

/** Commands at which the single-point thrust shape is sampled: every 1/20. */
const SHAPE_SAMPLES = 20;

/** rpm/V → rad/s/V. */
const RPM_TO_RAD_PER_S = (2 * Math.PI) / 60;

/**
 * Torque constant from the speed constant: Kt = 1/Kv with Kv in rad/s/V, the ideal DC motor's
 * relation between back-EMF and torque (Drela, "First-Order DC Electric Motor Model", MIT, 2007:
 * Q = (i - i₀)/Kv). N·m/A.
 */
export function torqueConstantNmPerA(kvRpmPerV: number): number {
  return 1 / (kvRpmPerV * RPM_TO_RAD_PER_S);
}

/**
 * The rotor curves of a propulsion part.
 *
 * - **Thrust.** Two or more test points: the points themselves, with (0, 0) in front when the
 *   test does not start at command 0 (a stopped motor gives no thrust); read by linear
 *   interpolation. One point: the shape `SINGLE_POINT_THRUST_EXPO` through that point.
 * - **Torque.** Q = k·T, because a fixed-pitch propeller's static thrust and torque both scale
 *   with the square of its speed (McCormick, "Aerodynamics, Aeronautics and Flight Mechanics",
 *   chapter 6). k comes from the test's highest point: Q = Kt·I there (`torqueConstantNmPerA`).
 *   Named approximations: the no-load current i₀ is not published and is taken as 0 (Q a little
 *   high), and the motor current equals the battery current, which is exact only at full
 *   throttle, where the ESC passes the battery voltage through.
 * - **Current.** Two or more points: the measured currents, (0, 0) in front as for thrust. One
 *   point: I = I₁·(T/T₁)^1.5, from momentum theory's ideal hover power P = T^1.5/√(2ρA)
 *   (Leishman, "Principles of Helicopter Aerodynamics", chapter 2) at a constant battery voltage
 *   and a constant overall efficiency (named approximation).
 *
 * `path` names the part in errors, e.g. `parts.motor`.
 */
export function rotorCurves(part: Propulsion, path: string): RotorCurves {
  const points = part.test.points;
  const top = points[points.length - 1];
  if (top === undefined || !(top[0] > 0 && top[1] > 0)) {
    throw new AircraftFileError([
      {
        path: `${path}.test.points`,
        message: "the highest test point needs a throttle and a thrust above 0",
      },
    ]);
  }
  const [c1, t1, i1] = top;
  const torquePerThrustM = (torqueConstantNmPerA(part.kv_rpm_per_v) * i1) / t1;

  let thrustCurveN: [number, number][];
  let currentCurveA: [number, number][];
  if (points.length === 1) {
    const e = SINGLE_POINT_THRUST_EXPO;
    const shape = (c: number) => (1 - e) * c + e * c * c;
    const thrust = (c: number) => (t1 * shape(c)) / shape(c1);
    const commands = Array.from({ length: SHAPE_SAMPLES + 1 }, (_, k) => k / SHAPE_SAMPLES);
    thrustCurveN = commands.map((c) => [c, thrust(c)]);
    currentCurveA = commands.map((c) => [c, i1 * (thrust(c) / t1) ** 1.5]);
  } else {
    const fromZero = (points[0]?.[0] ?? 0) > 0;
    const measured = (column: 1 | 2): [number, number][] => [
      ...(fromZero ? [[0, 0] as [number, number]] : []),
      ...points.map((p): [number, number] => [p[0], p[column]]),
    ];
    thrustCurveN = measured(1);
    currentCurveA = measured(2);
  }
  return {
    thrustCurveN,
    torqueCurveNm: thrustCurveN.map(([c, t]) => [c, torquePerThrustM * t]),
    currentCurveA,
  };
}
