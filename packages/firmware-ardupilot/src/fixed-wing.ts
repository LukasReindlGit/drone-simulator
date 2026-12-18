// The fixed-wing parameters of a tailsitter, derived from its aero bake (#36): the airspeeds
// ArduPlane's TECS flies between and the throttle that holds the cruise airspeed. Every value comes
// from the tables, the weight and the rotors' thrust in axial flow by the equations named at each
// function; docs/08-aerodynamics-and-mass.md, "Plane flight", walks through the example's numbers.
import { stallSpeedMps } from "@drone-sim/design";
import {
  ISA_SEA_LEVEL_DENSITY_KG_M3,
  interpolate,
  interpolateTables,
  type SimModel,
  STANDARD_GRAVITY_MPS2,
  thrustInAxialFlowN,
} from "@drone-sim/physics";

const DEG = 180 / Math.PI;

/**
 * Factor from the stall speed to AIRSPEED_MIN: "Should be set to 20% higher than level flight
 * stall speed" (the parameter's description, ArduPlane/Parameters.cpp, Plane-4.7.3).
 */
export const MIN_OVER_STALL = 1.2;
/**
 * Factor from AIRSPEED_MIN to AIRSPEED_MAX: "at least 50% above AIRSPEED_MIN to allow for accurate
 * TECS altitude control" (the parameter's description, ArduPlane/Parameters.cpp, Plane-4.7.3).
 */
export const MAX_OVER_MIN = 1.5;

/** Step of the airspeed scans, m/s. */
const SPEED_STEP_MPS = 0.1;
/** The top of the airspeed scans, m/s: the upper end of AIRSPEED_MAX's range in ArduPlane. */
const SPEED_TOP_MPS = 100;

/** Steady level flight at one airspeed. */
export interface LevelFlight {
  airspeedMps: number;
  /** Angle of attack, degrees. */
  alphaDeg: number;
  /** Lift and drag, N. */
  liftN: number;
  dragN: number;
  /** The rotors' thrust along the body axis that holds this flight, N. */
  thrustN: number;
}

/**
 * Steady, straight, level flight at airspeed V with the thrust along the body x axis, at an angle
 * α to the flight path. Force balance along and across the flight path (J. D. Anderson, Aircraft
 * Performance and Design (1999), chapter 4, the equations of motion with the thrust line inclined
 * to the flight path): T·cos α = D and L + T·sin α = W, so q·S·(C_L(α) + C_D(α)·tan α) = W, with
 * q = ½ρV², C_L and C_D from the tables at (α, β = 0, V). Solved for α by bisection between 0 and
 * the α of maximum lift at that speed, then T = D / cos α. Undefined below the speed at which the
 * wing can carry the weight. Named approximations: the tables are baked with the flaps at neutral,
 * so the flap deflection that trims the pitching moment and its drag are left out; no prop wash
 * over the wing (the main X is upstream of the propellers).
 */
export function levelFlight(
  model: SimModel,
  airspeedMps: number,
  gravityMps2 = STANDARD_GRAVITY_MPS2,
  airDensityKgPerM3 = ISA_SEA_LEVEL_DENSITY_KG_M3,
): LevelFlight | undefined {
  const tables = model.aero?.tables;
  if (tables === undefined) throw new RangeError("the model has no aero tables");
  const weightN = model.massKg * gravityMps2;
  const qS = 0.5 * airDensityKgPerM3 * airspeedMps * airspeedMps * tables.reference.areaM2;
  const at = (alphaDeg: number) => interpolateTables(tables, alphaDeg, 0, airspeedMps);
  // The α of maximum lift at this speed, in steps of half a degree up to 90°.
  let alphaMax = 0;
  let clMax = Number.NEGATIVE_INFINITY;
  for (let a = 0; a <= 90; a += 0.5) {
    const cl = at(a).CL;
    if (cl > clMax) {
      clMax = cl;
      alphaMax = a;
    }
  }
  const excess = (alphaDeg: number) => {
    const c = at(alphaDeg);
    return qS * (c.CL + c.CD * Math.tan(alphaDeg / DEG)) - weightN;
  };
  if (excess(alphaMax) < 0) return undefined;
  let lo = 0;
  let hi = alphaMax;
  for (let i = 0; i < 60; i++) {
    const mid = (lo + hi) / 2;
    if (excess(mid) < 0) lo = mid;
    else hi = mid;
  }
  const alphaDeg = (lo + hi) / 2;
  const c = at(alphaDeg);
  const dragN = qS * c.CD;
  return {
    airspeedMps,
    alphaDeg,
    liftN: qS * c.CL,
    dragN,
    thrustN: dragN / Math.cos(alphaDeg / DEG),
  };
}

/**
 * The rotors' thrust along the body x axis at motor command `command` with the air coming into
 * the discs at `axialMps` along their axes, N: each rotor's static thrust from its curve, reduced
 * by momentum theory in axial flow (`thrustInAxialFlowN`, the physics' own rotor model).
 */
export function rotorThrustN(
  model: SimModel,
  command: number,
  axialMps: number,
  airDensityKgPerM3 = ISA_SEA_LEVEL_DENSITY_KG_M3,
): number {
  return model.rotors.reduce((sum, r) => {
    const radius = (r.propDiameterM ?? 0) / 2;
    const area = Math.PI * radius * radius;
    const staticN = interpolate(r.thrustCurveN, command);
    const t = area > 0 ? thrustInAxialFlowN(staticN, area, airDensityKgPerM3, axialMps) : staticN;
    return sum + t * r.thrustAxisBody[0];
  }, 0);
}

/** The motor command 0..1 at which the rotors give `thrustN` (bisection; thrust grows with it). */
export function commandForThrust(
  model: SimModel,
  thrustN: number,
  axialMps: number,
  airDensityKgPerM3 = ISA_SEA_LEVEL_DENSITY_KG_M3,
): number {
  if (rotorThrustN(model, 1, axialMps, airDensityKgPerM3) < thrustN) {
    throw new RangeError(`the rotors cannot give ${thrustN.toFixed(2)} N at ${axialMps} m/s`);
  }
  let lo = 0;
  let hi = 1;
  for (let i = 0; i < 50; i++) {
    const mid = (lo + hi) / 2;
    if (rotorThrustN(model, mid, axialMps, airDensityKgPerM3) < thrustN) lo = mid;
    else hi = mid;
  }
  return (lo + hi) / 2;
}

/** The fixed-wing parameters and the numbers they come from. */
export interface FixedWing {
  /** Level-flight stall speed, m/s (`stallSpeedMps`). */
  stallMps: number;
  /** Speed of the least thrust in level flight (maximum L/D), m/s. */
  bestGlideMps: number;
  /** Level speed at full throttle, m/s. */
  fullThrottleMps: number;
  /** AIRSPEED_MIN, AIRSPEED_CRUISE, AIRSPEED_MAX, m/s. */
  airspeedMin: number;
  airspeedCruise: number;
  airspeedMax: number;
  /** Level flight at AIRSPEED_CRUISE. */
  cruise: LevelFlight;
  /** The motor command that holds it, 0..1. */
  cruiseCommand: number;
  /** TRIM_THROTTLE, %. */
  trimThrottlePct: number;
}

/**
 * The fixed-wing parameters of an aircraft with aero tables, for a tailsitter that flies on its
 * motors (no separate forward motor):
 * - AIRSPEED_MIN = ⌈1.2·V_s⌉ (`MIN_OVER_STALL`), V_s the level stall speed (`stallSpeedMps`).
 * - AIRSPEED_MAX = ⌈1.5·AIRSPEED_MIN⌉ (`MAX_OVER_MIN`), the least the firmware's guidance allows;
 *   it must stay below the level speed at full throttle (the same guidance), else this throws.
 * - AIRSPEED_CRUISE: the speed of maximum L/D, where level flight needs the least thrust, which
 *   for a propeller aircraft is also the speed of the longest range (Anderson, Aircraft
 *   Performance and Design, chapter 5, Breguet range), kept inside MIN..MAX. Integers, so the
 *   parameter file stays stable (MIN and MAX are integers in ArduPlane).
 * - TRIM_THROTTLE: the throttle that holds AIRSPEED_CRUISE level. In a tailsitter's fixed-wing
 *   flight ArduPlane hands the throttle to the copter motors as a thrust demand
 *   (QuadPlane::hold_stabilize → AC_AttitudeControl::set_throttle_out), which the motor model
 *   turns into a command (`thrustToActuator`). So TRIM_THROTTLE = 100·actuatorToThrust(c) with c
 *   the command at which the rotors in axial flow (V·cos α along their axes) give T = D / cos α.
 * `actuatorToThrust` is passed in: the motor model is the profile's.
 */
export function fixedWing(
  model: SimModel,
  actuatorToThrust: (command: number) => number,
  fullCommand: number,
  gravityMps2 = STANDARD_GRAVITY_MPS2,
  airDensityKgPerM3 = ISA_SEA_LEVEL_DENSITY_KG_M3,
): FixedWing {
  const tables = model.aero?.tables;
  if (tables === undefined) throw new RangeError("the model has no aero tables");
  const stallMps = stallSpeedMps(tables, model.massKg * gravityMps2, airDensityKgPerM3);
  const level = (v: number) => levelFlight(model, v, gravityMps2, airDensityKgPerM3);
  const available = (f: LevelFlight) =>
    rotorThrustN(model, fullCommand, f.airspeedMps * Math.cos(f.alphaDeg / DEG), airDensityKgPerM3);

  let bestGlideMps = Number.NaN;
  let leastThrust = Number.POSITIVE_INFINITY;
  let fullThrottleMps = Number.NaN;
  const start = Math.ceil(stallMps / SPEED_STEP_MPS) * SPEED_STEP_MPS;
  for (let i = 0; start + i * SPEED_STEP_MPS <= SPEED_TOP_MPS; i++) {
    const v = start + i * SPEED_STEP_MPS;
    const f = level(v);
    if (f === undefined) continue;
    if (f.thrustN < leastThrust) {
      leastThrust = f.thrustN;
      bestGlideMps = v;
    }
    if (available(f) >= f.thrustN) fullThrottleMps = v;
  }
  if (!Number.isFinite(fullThrottleMps)) {
    throw new RangeError("the rotors cannot hold level flight at any speed above the stall");
  }

  const airspeedMin = Math.ceil(MIN_OVER_STALL * stallMps);
  const airspeedMax = Math.ceil(MAX_OVER_MIN * airspeedMin);
  if (airspeedMax >= fullThrottleMps) {
    throw new RangeError(
      `AIRSPEED_MAX would be ${airspeedMax} m/s, not below the level speed at full throttle (${fullThrottleMps.toFixed(1)} m/s)`,
    );
  }
  const airspeedCruise = Math.min(airspeedMax, Math.max(airspeedMin, Math.round(bestGlideMps)));
  const cruise = level(airspeedCruise);
  if (cruise === undefined) throw new RangeError("no level flight at AIRSPEED_CRUISE");
  const cruiseCommand = commandForThrust(
    model,
    cruise.thrustN,
    airspeedCruise * Math.cos(cruise.alphaDeg / DEG),
    airDensityKgPerM3,
  );
  return {
    stallMps,
    bestGlideMps,
    fullThrottleMps,
    airspeedMin,
    airspeedCruise,
    airspeedMax,
    cruise,
    cruiseCommand,
    trimThrottlePct: Math.round(100 * actuatorToThrust(cruiseCommand)),
  };
}
