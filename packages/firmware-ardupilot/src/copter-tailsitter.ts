// FirmwareProfile for a quad "copter motor only" tailsitter on ArduPlane (QuadPlane), Plane-4.7.3.
// Four motors in an X control the aircraft in every flight phase; an aircraft with flaps on an X
// tail (#35) also gets them as control surfaces (x-tail-flaps.ts).
// Parameter names and values were read in the pinned release's source (docker/sitl), see the
// comments at each one. docs/07-architecture.md sections 3, 4 and 5.
import { interpolate, type SimModel, STANDARD_GRAVITY_MPS2, type Vec3 } from "@drone-sim/physics";
import type { PilotInput } from "@drone-sim/protocol";
import { fixedWing } from "./fixed-wing.js";
import type { RcChannels } from "./link.js";
import type { OutputMap } from "./outputs.js";
import type { ParamSet } from "./params.js";
import {
  checkXTailFlaps,
  flapTorquePerOutput,
  SERVO_FUNCTION,
  X_TAIL_FLAPS,
  X_TAIL_MIXING,
} from "./x-tail-flaps.js";

/** Turns an aircraft into what one firmware needs (architecture section 3). */
export interface FirmwareProfile {
  readonly name: string;
  /** The complete default parameter file for this aircraft. Throws if the profile cannot fly it. */
  params(model: SimModel): ParamSet;
  /** Which firmware output drives which actuator. */
  outputs(model: SimModel): OutputMap;
  /** Pilot input → the firmware's RC channels. */
  rc(pilot: PilotInput): RcChannels;
}

/** ArduPlane flight mode numbers (ArduPlane/mode.h, `Mode::Number`). */
export const PLANE_MODE = {
  CRUISE: 7,
  QSTABILIZE: 17,
  QHOVER: 18,
  QLOITER: 19,
  QLAND: 20,
} as const;

/**
 * The flight mode switch (RC5), as a 3-position switch at 1000, 1500 and 2000 µs. ArduPilot
 * splits the channel into six bands (RC_Channel::read_6pos_switch: <1231, <1361, <1491, <1621,
 * <1750, above), so the positions land in FLTMODE1, FLTMODE4 and FLTMODE6. Proposed set for
 * milestone 1; the choice is open question 4 of docs/07-architecture.md section 13.
 */
export const MODE_SWITCH = [
  { mode: "QHOVER", pwmUs: 1000 },
  { mode: "QLOITER", pwmUs: 1500 },
  { mode: "QLAND", pwmUs: 2000 },
  // Fixed-wing flight (#36): FLTMODE2, the band 1231..1360 µs, at its middle. Not a position of the
  // 3-position switch: the scripted transition test selects it, a "Fly like a plane" button later.
  { mode: "CRUISE", pwmUs: 1295 },
] as const;

/** The `PilotInput.buttons.mode` value that selects CRUISE: its index in `MODE_SWITCH`. */
const PLANE_POSITION = 3;

/** RC channel numbers (1-based), ArduPilot's RCMAP defaults plus the two switches. */
export const RC_CHANNEL = { roll: 1, pitch: 2, throttle: 3, yaw: 4, mode: 5, arm: 6 } as const;

/** QuadPlane motor outputs: SERVO5..8 = motor1..4, as QuadPlane assigns them by default. */
const MOTOR_CHANNELS = [5, 6, 7, 8] as const;
const PWM_MIN_US = 1000;
const PWM_MAX_US = 2000;

/**
 * ArduPilot's quad X motor order and spin directions (AP_MotorsMatrix::setup_quad_matrix,
 * MOTOR_FRAME_TYPE_X), in the copter frame: x forward, y right, z down. "ccw" is counter-clockwise
 * seen from above. The motor test (MAV_CMD_DO_MOTOR_TEST) numbers them clockwise from front right:
 * test 1 = motor1, test 2 = motor4, test 3 = motor2, test 4 = motor3.
 */
export const QUAD_X_MOTORS = [
  { actuator: "motor1", front: true, right: true, ccw: true },
  { actuator: "motor2", front: false, right: false, ccw: true },
  { actuator: "motor3", front: true, right: false, ccw: false },
  { actuator: "motor4", front: false, right: true, ccw: false },
] as const;

/**
 * A tailsitter's copter frame in its body frame (FRD, the fixed-wing frame). ArduPlane runs the
 * VTOL controllers on an AHRS view rotated by ROTATION_PITCH_90 when Q_TAILSIT_ENABLE > 0
 * (QuadPlane::setup, `ahrs.create_view`). Standing on its tail, the aircraft's belly faces the
 * copter frame's front, its right wing the copter frame's right, and its nose points up:
 * copter x = body +z, copter y = body +y, copter z (down) = body -x.
 * So copter roll is the aircraft's yaw axis and copter yaw is its (negative) roll axis.
 */
export function bodyToCopterFrame(v: Vec3): Vec3 {
  return [v[2], v[1], -v[0]];
}

const AXIS_TOLERANCE = 1e-6;

/**
 * Checks that the model's rotors are where ArduPilot expects motor1..4 of a quad X tailsitter:
 * thrust along body +x (the nose; up in hover), each motor in its quadrant of the copter frame
 * around the CG, and spinning the right way. "Counter-clockwise seen from above" is right-handed
 * about the copter frame's up axis, which is body +x: `spin` +1. Throws with the reason otherwise.
 */
export function checkQuadXTailsitter(model: SimModel): void {
  if (model.rotors.length !== 4) {
    throw new RangeError(`expected 4 rotors, the model has ${model.rotors.length}`);
  }
  for (const m of QUAD_X_MOTORS) {
    const r = model.rotors.find((x) => x.actuatorId === m.actuator);
    if (r === undefined) throw new RangeError(`no rotor drives ${m.actuator}`);
    const [ax, ay, az] = r.thrustAxisBody;
    if (
      Math.abs(ax - 1) > AXIS_TOLERANCE ||
      Math.abs(ay) > AXIS_TOLERANCE ||
      Math.abs(az) > AXIS_TOLERANCE
    ) {
      throw new RangeError(`${m.actuator}: thrust axis must be body +x (the nose)`);
    }
    const arm = bodyToCopterFrame([
      r.positionBody[0] - model.cgBody[0],
      r.positionBody[1] - model.cgBody[1],
      r.positionBody[2] - model.cgBody[2],
    ]);
    if (arm[0] === 0 || arm[1] === 0 || arm[0] > 0 !== m.front || arm[1] > 0 !== m.right) {
      const where = `${m.front ? "front" : "back"} ${m.right ? "right" : "left"}`;
      throw new RangeError(
        `${m.actuator}: must be ${where} of the CG in the copter frame (body ${m.front ? "+z" : "-z"}, ${m.right ? "+y" : "-y"})`,
      );
    }
    const spin = m.ccw ? 1 : -1;
    if (r.spin !== spin) {
      throw new RangeError(
        `${m.actuator}: must spin ${m.ccw ? "counter-clockwise" : "clockwise"} seen from above (spin ${spin})`,
      );
    }
  }
}

/**
 * The throttle channel's threshold below which ArduPilot declares a throttle failsafe (THR_FS_VALUE,
 * its default 950 µs, written out), and what the profile sends when the pilot link is lost: 900 µs,
 * the "below range" value receivers send in failsafe.
 */
const THROTTLE_FAILSAFE_VALUE_US = 950;
const FAILSAFE_THROTTLE_PWM = 900;

/** Stick -1..1 → PWM, centre 1500 µs, ±500 µs. Clamped: a gamepad may overshoot slightly. */
function stickPwm(x: number): number {
  return Math.round(1500 + 500 * Math.min(1, Math.max(-1, x)));
}

/** ArduPilot's motor model parameters (Q_M_SPIN_ARM, _MIN, _MAX, Q_M_THST_EXPO). */
export interface MotorModel {
  readonly spinArm: number;
  readonly spinMin: number;
  readonly spinMax: number;
  readonly thrustExpo: number;
}

/**
 * The firmware's defaults (AP_MotorsMulticopter.h: AP_MOTORS_SPIN_ARM_DEFAULT 0.10,
 * AP_MOTORS_SPIN_MIN_DEFAULT 0.15, AP_MOTORS_SPIN_MAX_DEFAULT 0.95, AP_MOTORS_THST_EXPO_DEFAULT
 * 0.65, Plane-4.7.3). The profile keeps SPIN_MAX and THST_EXPO and derives SPIN_MIN
 * (`motorModel`).
 */
export const ARDUPILOT_MOTOR_DEFAULTS: MotorModel = {
  spinArm: 0.1,
  spinMin: 0.15,
  spinMax: 0.95,
  thrustExpo: 0.65,
};

/**
 * ArduPilot's motor model: actuator output (0..1 of the PWM range, the physics' motor command)
 * → expected thrust as a fraction of the maximum (Thrust_Linearization::actuator_to_thrust in
 * AP_Motors_Thrust_Linearization.cpp): with x = (a - spinMin) / (spinMax - spinMin),
 * thrust = e·x² + (1 - e)·x. The firmware inverts this to linearise its thrust demand.
 */
export function actuatorToThrust(
  actuator: number,
  motor: MotorModel = ARDUPILOT_MOTOR_DEFAULTS,
): number {
  const { spinMin, spinMax, thrustExpo: e } = motor;
  const x = Math.min(1, Math.max(0, (actuator - spinMin) / (spinMax - spinMin)));
  return e * x * x + (1 - e) * x;
}

/**
 * The inverse, as the firmware applies it to every thrust demand t (Thrust_Linearization::
 * thrust_to_actuator and apply_thrust_curve_and_volt_scaling, with no battery scaling and
 * lift_max 1): x = ((e - 1) + √((1 - e)² + 4·e·t)) / (2·e), a = spinMin + (spinMax - spinMin)·x.
 */
export function thrustToActuator(
  thrust: number,
  motor: MotorModel = ARDUPILOT_MOTOR_DEFAULTS,
): number {
  const { spinMin, spinMax, thrustExpo: e } = motor;
  const t = Math.min(1, Math.max(0, thrust));
  const x = e === 0 ? t : (e - 1 + Math.sqrt((1 - e) * (1 - e) + 4 * e * t)) / (2 * e);
  return spinMin + (spinMax - spinMin) * Math.min(1, Math.max(0, x));
}

/** Total thrust of the rotors along the nose (up in hover) at motor command c, N. */
function liftAt(model: SimModel, c: number): number {
  return model.rotors.reduce(
    (sum, r) => sum + r.thrustAxisBody[0] * interpolate(r.thrustCurveN, c),
    0,
  );
}

/** The command 0..1 at which the rotors together lift `targetN`, by bisection (thrust grows). */
function commandForLift(model: SimModel, targetN: number): number {
  let lo = 0;
  let hi = 1;
  for (let i = 0; i < 50; i++) {
    const mid = (lo + hi) / 2;
    if (liftAt(model, mid) < targetN) lo = mid;
    else hi = mid;
  }
  return (lo + hi) / 2;
}

/**
 * The reference airframe: the hand-written X-wing of the first closed-loop hover (#6,
 * packages/host/src/xwing-tailsitter.ts), which flew, held 3 m and landed on SITL with the
 * firmware's own motor model and rate gains. The profile keeps the two dimensionless quantities
 * that decide how that closed loop behaves, so every aircraft gets the loop the reference had:
 *
 * - `thrustFloorRatio`: all rotors at Q_M_SPIN_MIN together lift this fraction of the weight.
 *   Reference: 4 · T(0.15) / (m·g) = 4 · 0.34375 N / (0.7 kg · 9.80665 m/s²) = 0.2003.
 * - `authority`: angular acceleration per unit of the rate controller's output about the copter
 *   frame's roll, pitch and yaw axes at hover, rad/s² (`controlAuthority`, the reference's value).
 *
 * The host's tests recompute both from the reference model, so they cannot drift from it.
 */
export const REFERENCE_AIRFRAME = {
  thrustFloorRatio: 0.2003,
  authority: { roll: 132.684, pitch: 132.684, yaw: 12.7938 },
} as const;

/** ArduPilot refuses to arm above this Q_M_SPIN_MIN (AP_MotorsMulticopter::arming_checks). */
const SPIN_MIN_MAX = 0.3;
/** The range ArduPilot clamps Q_M_THST_HOVER to (AP_MOTORS_THST_HOVER_MIN / _MAX). */
const THST_HOVER_RANGE = [0.125, 0.6875] as const;

/**
 * ArduPilot's motor model for this aircraft. Q_M_SPIN_MIN is the command at which all rotors
 * together lift `REFERENCE_AIRFRAME.thrustFloorRatio` of the weight (Σ Tᵢ(SPIN_MIN) = r·m·g,
 * solved by bisection on the thrust curves), rounded to 0.001. That is the reference's thrust
 * floor: the lowest thrust the firmware commands in flight stays far enough below the weight to
 * descend, land and steer down, and far enough above zero to keep the propellers turning.
 * Q_M_SPIN_ARM stays at its default unless that is above SPIN_MIN (the firmware refuses to arm
 * with SPIN_ARM > SPIN_MIN); SPIN_MAX and THST_EXPO keep their defaults.
 * Throws if SPIN_MIN comes out above what the firmware accepts.
 */
export function motorModel(model: SimModel, gravityMps2 = STANDARD_GRAVITY_MPS2): MotorModel {
  const floorN = REFERENCE_AIRFRAME.thrustFloorRatio * model.massKg * gravityMps2;
  const spinMin = Math.round(commandForLift(model, floorN) * 1000) / 1000;
  if (spinMin > SPIN_MIN_MAX) {
    throw new RangeError(
      `Q_M_SPIN_MIN would be ${spinMin}, above the ${SPIN_MIN_MAX} ArduPilot accepts: the rotors are too weak for this weight`,
    );
  }
  if (spinMin <= 0)
    throw new RangeError("Q_M_SPIN_MIN would be 0: the motors would stop in flight");
  return {
    ...ARDUPILOT_MOTOR_DEFAULTS,
    spinMin,
    spinArm: Math.min(ARDUPILOT_MOTOR_DEFAULTS.spinArm, spinMin),
  };
}

/**
 * The motor command at which the rotors carry the weight in upright hover, found by bisection on
 * the measured thrust curves (thrust grows with the command). Throws if full command cannot.
 */
export function hoverCommand(model: SimModel, gravityMps2 = STANDARD_GRAVITY_MPS2): number {
  const weightN = model.massKg * gravityMps2;
  if (liftAt(model, 1) <= weightN) throw new RangeError("the rotors cannot lift the aircraft");
  return commandForLift(model, weightN);
}

/**
 * Q_M_THST_HOVER, the hover throttle the altitude controller starts from: the thrust fraction
 * ArduPilot's motor model (`motor`, the aircraft's own by default) expects at the hover command.
 * Rounded to 0.001 so the parameter file stays stable. The firmware keeps refining it in flight
 * (Q_M_HOVER_LEARN, default on).
 */
export function hoverThrottle(
  model: SimModel,
  motor: MotorModel = motorModel(model),
  gravityMps2 = STANDARD_GRAVITY_MPS2,
): number {
  return Math.round(actuatorToThrust(hoverCommand(model, gravityMps2), motor) * 1000) / 1000;
}

/** A value per axis of the copter frame (roll, pitch, yaw as ArduPilot's VTOL controller sees them). */
export interface PerAxis<T> {
  roll: T;
  pitch: T;
  yaw: T;
}

/**
 * Magnitude of every quad X motor's roll, pitch and yaw factor after AP_MotorsMatrix::
 * normalise_rpy_factors, which scales each axis to ±0.5; the quad X's four motors at ±45° and
 * ±135° (setup_quad_matrix) all have the same magnitude.
 */
const MIXER_FACTOR = 0.5;
/** Step in the thrust demand for the slopes at hover, a fraction of the full range. */
const SLOPE_STEP = 0.02;

/**
 * Control authority at hover, rad/s² per unit of the rate controller's output, per axis of the
 * copter frame. The mixer turns an output u on one axis into a thrust demand ±0.5·u on each motor
 * (`MIXER_FACTOR`, AP_MotorsMatrix::output_armed_stabilizing), the motor model turns the demand
 * into a command (`thrustToActuator`), and the rotor curves give the thrust and the propeller
 * torque. Linearised about the hover (a first-order Taylor expansion at the hover thrust demand,
 * the slopes taken as central differences ±`SLOPE_STEP` on the curves):
 *
 *   roll:  α = Σᵢ 0.5·|yᵢ|·dTᵢ/dt / I_roll,   pitch: α = Σᵢ 0.5·|xᵢ|·dTᵢ/dt / I_pitch,
 *   yaw:   α = Σᵢ 0.5·dQᵢ/dt / I_yaw,
 *
 * with xᵢ, yᵢ the rotor's position from the CG in the copter frame (`bodyToCopterFrame`), Tᵢ its
 * thrust and Qᵢ its propeller torque, both over the thrust demand t (Euler's rotation equation
 * about one principal axis, I·α = τ). The copter frame's roll, pitch and yaw axes are body z, y
 * and -x, so I_roll = I_zz, I_pitch = I_yy, I_yaw = I_xx. An aircraft with X-tail flaps (#35)
 * adds their moment per unit of output at hover, in the slipstream of the motors at the hover
 * command (`flapTorquePerOutput`, x-tail-flaps.ts). Named approximations: products of inertia are
 * left out (zero for a symmetric airframe), every motor sits at the common hover command, and the
 * firmware's air density compensation is taken as 1.
 */
export function controlAuthority(
  model: SimModel,
  motor: MotorModel = motorModel(model),
  gravityMps2 = STANDARD_GRAVITY_MPS2,
): PerAxis<number> {
  const tHover = actuatorToThrust(hoverCommand(model, gravityMps2), motor);
  const lo = Math.max(0, tHover - SLOPE_STEP);
  const hi = Math.min(1, tHover + SLOPE_STEP);
  const slope = (curve: SimModel["rotors"][number]["thrustCurveN"]) =>
    (interpolate(curve, thrustToActuator(hi, motor)) -
      interpolate(curve, thrustToActuator(lo, motor))) /
    (hi - lo);
  const torque = { roll: 0, pitch: 0, yaw: 0 };
  for (const r of model.rotors) {
    const [x, y] = bodyToCopterFrame([
      r.positionBody[0] - model.cgBody[0],
      r.positionBody[1] - model.cgBody[1],
      r.positionBody[2] - model.cgBody[2],
    ]);
    const dT = slope(r.thrustCurveN);
    torque.roll += MIXER_FACTOR * Math.abs(y) * dT;
    torque.pitch += MIXER_FACTOR * Math.abs(x) * dT;
    torque.yaw += MIXER_FACTOR * slope(r.torqueCurveNm);
  }
  // The flaps (#35): the same rate controller output also moves them, and at hover they sit in
  // the propellers' slipstream.
  const flaps = flapTorquePerOutput(model, hoverCommand(model, gravityMps2));
  torque.roll += flaps.roll;
  torque.pitch += flaps.pitch;
  torque.yaw += flaps.yaw;
  const inertia = model.inertiaBody;
  return {
    roll: torque.roll / inertia[2][2],
    pitch: torque.pitch / inertia[1][1],
    yaw: torque.yaw / inertia[0][0],
  };
}

/** One axis of the rate controller: Q_A_RAT_<axis>_P, _I, _D, _FF. */
export interface RateGains {
  p: number;
  i: number;
  d: number;
  ff: number;
}

/**
 * The firmware's rate gains for a quad tailsitter at Plane-4.7.3: AC_AttitudeControl_Multi.h
 * (AC_ATC_MULTI_RATE_RP_D 0.0036, YAW_D 0), overridden by QuadPlane's defaults_table
 * (quadplane.cpp: RLL and PIT P 0.25, I 0.25) and then by Tailsitter's defaults_table_tailsitter
 * (tailsitter.cpp: PIT_FF 0.2, YAW_FF 0.2, YAW_I 0.18). YAW_P is AC_ATC_MULTI_RATE_YAW_P 0.18.
 * These flew the reference airframe (`REFERENCE_AIRFRAME`).
 */
export const DEFAULT_RATE_GAINS: PerAxis<RateGains> = {
  roll: { p: 0.25, i: 0.25, d: 0.0036, ff: 0 },
  pitch: { p: 0.25, i: 0.25, d: 0.0036, ff: 0.2 },
  yaw: { p: 0.18, i: 0.18, d: 0, ff: 0.2 },
};

/** x to 4 significant digits, so the parameter file stays stable. */
function significant4(x: number): number {
  return Number(x.toPrecision(4));
}

/**
 * Rate gains scaled to the aircraft so its rate loops are the reference's. On each axis the plant
 * from the rate controller's output u to the body rate ω is an integrator, ω = (α/s)·u with α the
 * control authority (`controlAuthority`); with a PID controller C(s) the loop transfer function
 * is L(s) = C(s)·α/s (Åström, Murray, "Feedback Systems", 2nd ed., section 11.1). Scaling every
 * term of C (P, I, D and the feedforward FF) by k = α_ref / α keeps L(s) and therefore the
 * crossover, phase margin and the response to a rate demand those of the reference, which flew
 * with `DEFAULT_RATE_GAINS`. Rounded to 4 significant digits.
 */
export function rateGains(
  model: SimModel,
  motor: MotorModel = motorModel(model),
  gravityMps2 = STANDARD_GRAVITY_MPS2,
): PerAxis<RateGains> {
  const authority = controlAuthority(model, motor, gravityMps2);
  const scaled = (axis: keyof PerAxis<RateGains>): RateGains => {
    const k = REFERENCE_AIRFRAME.authority[axis] / authority[axis];
    const g = DEFAULT_RATE_GAINS[axis];
    return {
      p: significant4(g.p * k),
      i: significant4(g.i * k),
      d: significant4(g.d * k),
      ff: significant4(g.ff * k),
    };
  };
  return { roll: scaled("roll"), pitch: scaled("pitch"), yaw: scaled("yaw") };
}

/** Servo PWM of the flaps: SERVOn_MIN, _TRIM, _MAX, symmetric about trim. */
const FLAP_PWM = { min: 1000, trim: 1500, max: 2000 } as const;

/**
 * The flap outputs (#35): SERVO1..4 drive flap1..4 through ArduPlane's differential spoiler
 * functions with the reversals of `X_TAIL_FLAPS`, and the mixer parameters of `X_TAIL_MIXING`
 * written out (DSPOILER_OPTS 3, DSPOILER_AILMTCH 100, DSPOILR_RUD_RATE 100, no crow flaps,
 * MIXING_GAIN 0.5, MIXING_OFFSET 0: the firmware's defaults, which the authority and the tests
 * assume). Without flaps SERVO1..4 have no function, as before.
 */
function flapParams(model: SimModel): [string, number][] {
  if ((model.flaps ?? []).length === 0) {
    return [1, 2, 3, 4].map((ch): [string, number] => [`SERVO${ch}_FUNCTION`, 0]);
  }
  return [
    ...X_TAIL_FLAPS.flatMap((x): [string, number][] => [
      [`SERVO${x.channel}_FUNCTION`, SERVO_FUNCTION[x.fn]],
      [`SERVO${x.channel}_REVERSED`, x.reversed ? 1 : 0],
      [`SERVO${x.channel}_MIN`, FLAP_PWM.min],
      [`SERVO${x.channel}_TRIM`, FLAP_PWM.trim],
      [`SERVO${x.channel}_MAX`, FLAP_PWM.max],
    ]),
    ["DSPOILER_OPTS", 3],
    ["DSPOILER_AILMTCH", 100],
    ["DSPOILR_RUD_RATE", X_TAIL_MIXING.rudderRate * 100],
    ["DSPOILER_CROW_W1", 0],
    ["DSPOILER_CROW_W2", 0],
    ["MIXING_GAIN", X_TAIL_MIXING.mixingGain],
    ["MIXING_OFFSET", 0],
  ];
}

/**
 * Plane flight (#36): CRUISE on FLTMODE2 and the fixed-wing parameters from the aero tables
 * (`fixedWing`, fixed-wing.ts), or FLTMODE2 = QHOVER for a model without tables.
 * - CRUISE (mode 7): the plane holds altitude, heading and AIRSPEED_CRUISE with centred sticks.
 *   On FLTMODE2 (RC5 1231..1360 µs, `MODE_SWITCH`), not a position of the 3-position switch.
 * - ARSPD_USE 1: TECS flies on the airspeed sensor (SITL's simulated pitot); without it the
 *   firmware estimates the airspeed from the ground speed and its wind estimate.
 * - AIRSPEED_MIN, _CRUISE, _MAX and TRIM_THROTTLE: `fixedWing`, with the profile's motor model, so
 *   TRIM_THROTTLE is the thrust demand the firmware turns into the cruise command.
 * - Q_TAILSIT_RAT_FW 50 °/s: the parameter's declared default, written out because the firmware
 *   replaces an unset value with Q_TAILSIT_ANGLE / (Q_TRANSITION_MS / 2) = 45 / 2.5 = 18 °/s
 *   (Tailsitter::setup). At 18 °/s the aircraft sinks through 2.5 s of tipping over before its
 *   wings carry it; Q_TAILSIT_RAT_VT is 50 °/s by default too, so both transitions pitch alike.
 */
function planeParams(model: SimModel, motor: MotorModel): [string, number][] {
  if (model.aero === undefined) return [["FLTMODE2", PLANE_MODE.QHOVER]];
  const fw = fixedWing(model, (c) => actuatorToThrust(c, motor), motor.spinMax);
  return [
    ["FLTMODE2", PLANE_MODE.CRUISE],
    ["ARSPD_USE", 1],
    ["AIRSPEED_MIN", fw.airspeedMin],
    ["AIRSPEED_CRUISE", fw.airspeedCruise],
    ["AIRSPEED_MAX", fw.airspeedMax],
    ["TRIM_THROTTLE", fw.trimThrottlePct],
    ["Q_TAILSIT_RAT_FW", 50],
  ];
}

/**
 * The parameters, in groups. Values not listed keep the firmware's defaults of the pinned release.
 * Every value is either required by the frame or chosen to match the physics model; the comments
 * say which.
 */
function tailsitterParams(model: SimModel): [string, number][] {
  const motor = motorModel(model);
  const hover = hoverThrottle(model, motor);
  const [hoverMin, hoverMax] = THST_HOVER_RANGE;
  if (hover < hoverMin || hover > hoverMax) {
    throw new RangeError(
      `Q_M_THST_HOVER would be ${hover}, outside the ${hoverMin}..${hoverMax} ArduPilot accepts: the thrust does not suit this weight`,
    );
  }
  const gains = rateGains(model, motor);
  return [
    // Frame. QuadPlane with a quad X (AP_Motors frame class 1, type 1).
    ["Q_ENABLE", 1],
    ["Q_FRAME_CLASS", 1],
    ["Q_FRAME_TYPE", 1],
    // Tailsitter, "Enable Always": copter motors only, Q-assist forced on, arming only in Q modes
    // (Tailsitter::setup, tailsitter.cpp). Kept with flaps (#35): in the VTOL modes the firmware
    // drives the control surfaces from the copter controller either way (Tailsitter::output);
    // what changes between 1 and 2 is fixed-wing flight, which is out of scope until the
    // transition work.
    ["Q_TAILSIT_ENABLE", 2],
    // Motors that stay active in fixed-wing flight: all four (bitmask), there is nothing else.
    ["Q_TAILSIT_MOTMX", 15],
    // Main loop rate: QuadPlane's own default (Plane::load_parameters sets 300 with Q_ENABLE).
    // SIM_RATE_HZ 1200 (the SITL default) gives exactly four physics steps per loop.
    ["SCHED_LOOP_RATE", 300],
    ["SIM_RATE_HZ", 1200],
    // Outputs: no forward motor. Motors on SERVO5..8; the X tail's flaps on SERVO1..4 when the
    // aircraft has them (`flapParams`), else nothing there.
    ...flapParams(model),
    ...MOTOR_CHANNELS.map((ch, i): [string, number] => [`SERVO${ch}_FUNCTION`, 33 + i]),
    // Motor PWM range; the output map scales the same range to the command 0..1.
    ["Q_M_PWM_TYPE", 0],
    ["Q_M_PWM_MIN", PWM_MIN_US],
    ["Q_M_PWM_MAX", PWM_MAX_US],
    // Motor model: SPIN_MIN (and SPIN_ARM below it) from the thrust curves (`motorModel`),
    // SPIN_MAX and THST_EXPO the firmware's defaults, written out because the hover throttle and
    // the rate gains depend on them. The hover throttle from the weight and the thrust curves.
    ["Q_M_SPIN_ARM", motor.spinArm],
    ["Q_M_SPIN_MIN", motor.spinMin],
    ["Q_M_SPIN_MAX", motor.spinMax],
    ["Q_M_THST_EXPO", motor.thrustExpo],
    ["Q_M_THST_HOVER", hover],
    // Rate controller gains scaled to the aircraft's control authority (`rateGains`). Copter
    // frame: roll is the aircraft's yaw axis, yaw its roll axis (`bodyToCopterFrame`).
    ...(["roll", "pitch", "yaw"] as const).flatMap((axis): [string, number][] => {
      const name = { roll: "RLL", pitch: "PIT", yaw: "YAW" }[axis];
      const g = gains[axis];
      return [
        [`Q_A_RAT_${name}_P`, g.p],
        [`Q_A_RAT_${name}_I`, g.i],
        [`Q_A_RAT_${name}_D`, g.d],
        [`Q_A_RAT_${name}_FF`, g.ff],
      ];
    }),
    // No battery voltage compensation: the physics' thrust curves do not depend on the voltage.
    ["Q_M_BAT_VOLT_MAX", 0],
    ["Q_M_BAT_VOLT_MIN", 0],
    // RC input: sticks and switches at 1000..2000 µs, centre 1500 (the profile's `rc`).
    ...[1, 2, 3, 4, 5, 6].flatMap((ch): [string, number][] => [
      [`RC${ch}_MIN`, 1000],
      [`RC${ch}_MAX`, 2000],
      [`RC${ch}_TRIM`, ch === RC_CHANNEL.throttle ? 1000 : 1500],
    ]),
    // Throttle failsafe on (THR_FAILSAFE 1): the throttle channel below THR_FS_VALUE is a lost
    // link (the profile's `rc` sends it for `PilotInput.failsafe`). Observed on Plane-4.7.3 SITL
    // (packages/host/src/gamepad-sitl.test.ts): "RC Short Failsafe: switched to QLand" from both
    // QHOVER and QLOITER, then it lands and disarms.
    ["THR_FAILSAFE", 1],
    ["THR_FS_VALUE", THROTTLE_FAILSAFE_VALUE_US],
    // Flight modes on RC5; FLTMODE2, 3 and 5 repeat their neighbours so an in-between PWM
    // still selects a sensible mode.
    ["FLTMODE_CH", RC_CHANNEL.mode],
    ["FLTMODE1", PLANE_MODE.QHOVER],
    // Plane flight (#36) only with aero tables: without them nothing says how it flies on its
    // wings, and FLTMODE2 repeats QHOVER as before.
    ...planeParams(model, motor),
    ["FLTMODE3", PLANE_MODE.QLOITER],
    ["FLTMODE4", PLANE_MODE.QLOITER],
    ["FLTMODE5", PLANE_MODE.QLAND],
    ["FLTMODE6", PLANE_MODE.QLAND],
    ["INITIAL_MODE", PLANE_MODE.QHOVER],
    // Arm and disarm with a switch on RC6 (RC_Channel::AUX_FUNC::ARMDISARM = 153), not with the
    // rudder stick, so a yaw input can never arm the aircraft.
    [`RC${RC_CHANNEL.arm}_OPTION`, 153],
    ["ARMING_RUDDER", 0],
  ];
}

export const COPTER_TAILSITTER: FirmwareProfile = {
  name: "ardupilot-copter-tailsitter",

  params(model) {
    checkQuadXTailsitter(model);
    checkXTailFlaps(model);
    return new Map(tailsitterParams(model));
  },

  outputs(model) {
    checkQuadXTailsitter(model);
    checkXTailFlaps(model);
    const motors: OutputMap = QUAD_X_MOTORS.map((m, i) => ({
      channel: MOTOR_CHANNELS[i] as number,
      actuator: m.actuator,
      kind: "motor" as const,
      pwmMinUs: PWM_MIN_US,
      pwmMaxUs: PWM_MAX_US,
    }));
    if ((model.flaps ?? []).length === 0) return motors;
    return [
      ...X_TAIL_FLAPS.map((x) => ({
        channel: x.channel,
        actuator: x.actuator,
        kind: "servo" as const,
        pwmMinUs: FLAP_PWM.min,
        pwmTrimUs: FLAP_PWM.trim,
        pwmMaxUs: FLAP_PWM.max,
      })),
      ...motors,
    ];
  },

  /**
   * ArduPilot's stick conventions (RC input setup docs; RC_Channel): high PWM is roll right,
   * pitch back (nose up), throttle up and yaw right.
   */
  rc(p) {
    // The 3-position switch clamps (any position past it is QLAND, as before #36); CRUISE only
    // on its own index, so a stray large mode value never selects plane flight.
    const position = Math.round(p.buttons.mode);
    const mode =
      position === PLANE_POSITION
        ? MODE_SWITCH[PLANE_POSITION]
        : MODE_SWITCH[Math.min(2, Math.max(0, position))];
    const ch: number[] = [];
    // Lost pilot link: a receiver in failsafe drives the throttle channel below the failsafe
    // threshold (THR_FS_VALUE) and the firmware's own throttle failsafe takes over. The other
    // sticks centre, the switches keep their position (a disarm here would drop the aircraft).
    const lost = p.failsafe === true;
    ch[RC_CHANNEL.throttle - 1] = lost ? FAILSAFE_THROTTLE_PWM : stickPwm(2 * p.throttle - 1);
    ch[RC_CHANNEL.roll - 1] = stickPwm(lost ? 0 : p.roll);
    ch[RC_CHANNEL.pitch - 1] = stickPwm(lost ? 0 : p.pitch);
    ch[RC_CHANNEL.yaw - 1] = stickPwm(lost ? 0 : p.yaw);
    ch[RC_CHANNEL.mode - 1] = mode?.pwmUs ?? 1000;
    ch[RC_CHANNEL.arm - 1] = p.buttons.arm ? 2000 : 1000;
    return ch;
  },
};
