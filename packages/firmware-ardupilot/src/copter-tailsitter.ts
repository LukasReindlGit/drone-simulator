// FirmwareProfile for a quad "copter motor only" tailsitter on ArduPlane (QuadPlane), Plane-4.7.3.
// Four motors in an X, no control surfaces: the motors control the aircraft in every flight phase.
// Parameter names and values were read in the pinned release's source (docker/sitl), see the
// comments at each one. docs/07-architecture.md sections 3, 4 and 5.
import { interpolate, type SimModel, STANDARD_GRAVITY_MPS2, type Vec3 } from "@drone-sim/physics";
import type { PilotInput } from "@drone-sim/protocol";
import type { RcChannels } from "./link.js";
import type { OutputMap } from "./outputs.js";
import type { ParamSet } from "./params.js";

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
export const PLANE_MODE = { QSTABILIZE: 17, QHOVER: 18, QLOITER: 19, QLAND: 20 } as const;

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
] as const;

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

/** Stick -1..1 → PWM, centre 1500 µs, ±500 µs. Clamped: a gamepad may overshoot slightly. */
function stickPwm(x: number): number {
  return Math.round(1500 + 500 * Math.min(1, Math.max(-1, x)));
}

/**
 * ArduPilot's motor model: actuator output (0..1 of the PWM range, the physics' motor command)
 * → expected thrust as a fraction of the maximum (Thrust_Linearization::actuator_to_thrust in
 * AP_Motors_Thrust_Linearization.cpp): with x = (a - spinMin) / (spinMax - spinMin),
 * thrust = e·x² + (1 - e)·x. The firmware inverts this to linearise its thrust demand.
 */
export const MOTOR_MODEL = {
  spinArm: 0.1,
  spinMin: 0.15,
  spinMax: 0.95,
  thrustExpo: 0.65,
} as const;

export function actuatorToThrust(actuator: number): number {
  const { spinMin, spinMax, thrustExpo: e } = MOTOR_MODEL;
  const x = Math.min(1, Math.max(0, (actuator - spinMin) / (spinMax - spinMin)));
  return e * x * x + (1 - e) * x;
}

/**
 * The motor command at which the rotors carry the weight in upright hover, found by bisection on
 * the measured thrust curves (thrust grows with the command). Throws if full command cannot.
 */
export function hoverCommand(model: SimModel, gravityMps2 = STANDARD_GRAVITY_MPS2): number {
  const weightN = model.massKg * gravityMps2;
  const total = (c: number) =>
    model.rotors.reduce((sum, r) => sum + r.thrustAxisBody[0] * interpolate(r.thrustCurveN, c), 0);
  if (total(1) <= weightN) throw new RangeError("the rotors cannot lift the aircraft");
  let lo = 0;
  let hi = 1;
  for (let i = 0; i < 50; i++) {
    const mid = (lo + hi) / 2;
    if (total(mid) < weightN) lo = mid;
    else hi = mid;
  }
  return (lo + hi) / 2;
}

/**
 * Q_M_THST_HOVER, the hover throttle the altitude controller starts from: the thrust fraction
 * ArduPilot's motor model expects at the hover command. Rounded to 0.001 so the parameter file
 * stays stable. The firmware keeps refining it in flight (Q_M_HOVER_LEARN, default on).
 */
export function hoverThrottle(model: SimModel): number {
  return Math.round(actuatorToThrust(hoverCommand(model)) * 1000) / 1000;
}

/**
 * The parameters, in groups. Values not listed keep the firmware's defaults of the pinned release.
 * Every value is either required by the frame or chosen to match the physics model; the comments
 * say which.
 */
function tailsitterParams(model: SimModel): [string, number][] {
  return [
    // Frame. QuadPlane with a quad X (AP_Motors frame class 1, type 1).
    ["Q_ENABLE", 1],
    ["Q_FRAME_CLASS", 1],
    ["Q_FRAME_TYPE", 1],
    // Tailsitter, "Enable Always": copter motors only, Q-assist forced on, arming only in Q modes
    // (Tailsitter::setup, tailsitter.cpp).
    ["Q_TAILSIT_ENABLE", 2],
    // Motors that stay active in fixed-wing flight: all four (bitmask), there is nothing else.
    ["Q_TAILSIT_MOTMX", 15],
    // Main loop rate: QuadPlane's own default (Plane::load_parameters sets 300 with Q_ENABLE).
    // SIM_RATE_HZ 1200 (the SITL default) gives exactly four physics steps per loop.
    ["SCHED_LOOP_RATE", 300],
    ["SIM_RATE_HZ", 1200],
    // Outputs: no control surfaces, no forward motor. Motors on SERVO5..8.
    ["SERVO1_FUNCTION", 0],
    ["SERVO2_FUNCTION", 0],
    ["SERVO3_FUNCTION", 0],
    ["SERVO4_FUNCTION", 0],
    ...MOTOR_CHANNELS.map((ch, i): [string, number] => [`SERVO${ch}_FUNCTION`, 33 + i]),
    // Motor PWM range; the output map scales the same range to the command 0..1.
    ["Q_M_PWM_TYPE", 0],
    ["Q_M_PWM_MIN", PWM_MIN_US],
    ["Q_M_PWM_MAX", PWM_MAX_US],
    // Motor model (the firmware's defaults, written out because hoverThrottle depends on them)
    // and the hover throttle computed from the aircraft's weight and thrust curves.
    ["Q_M_SPIN_ARM", MOTOR_MODEL.spinArm],
    ["Q_M_SPIN_MIN", MOTOR_MODEL.spinMin],
    ["Q_M_SPIN_MAX", MOTOR_MODEL.spinMax],
    ["Q_M_THST_EXPO", MOTOR_MODEL.thrustExpo],
    ["Q_M_THST_HOVER", hoverThrottle(model)],
    // No battery voltage compensation: the physics' thrust curves do not depend on the voltage.
    ["Q_M_BAT_VOLT_MAX", 0],
    ["Q_M_BAT_VOLT_MIN", 0],
    // RC input: sticks and switches at 1000..2000 µs, centre 1500 (the profile's `rc`).
    ...[1, 2, 3, 4, 5, 6].flatMap((ch): [string, number][] => [
      [`RC${ch}_MIN`, 1000],
      [`RC${ch}_MAX`, 2000],
      [`RC${ch}_TRIM`, ch === RC_CHANNEL.throttle ? 1000 : 1500],
    ]),
    // Flight modes on RC5; FLTMODE2, 3 and 5 repeat their neighbours so an in-between PWM
    // still selects a sensible mode.
    ["FLTMODE_CH", RC_CHANNEL.mode],
    ["FLTMODE1", PLANE_MODE.QHOVER],
    ["FLTMODE2", PLANE_MODE.QHOVER],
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
    return new Map(tailsitterParams(model));
  },

  outputs(model) {
    checkQuadXTailsitter(model);
    return QUAD_X_MOTORS.map((m, i) => ({
      channel: MOTOR_CHANNELS[i] as number,
      actuator: m.actuator,
      kind: "motor" as const,
      pwmMinUs: PWM_MIN_US,
      pwmMaxUs: PWM_MAX_US,
    }));
  },

  /**
   * ArduPilot's stick conventions (RC input setup docs; RC_Channel): high PWM is roll right,
   * pitch back (nose up), throttle up and yaw right.
   */
  rc(p) {
    const mode =
      MODE_SWITCH[Math.min(MODE_SWITCH.length - 1, Math.max(0, Math.round(p.buttons.mode)))];
    const ch: number[] = [];
    ch[RC_CHANNEL.roll - 1] = stickPwm(p.roll);
    ch[RC_CHANNEL.pitch - 1] = stickPwm(p.pitch);
    ch[RC_CHANNEL.throttle - 1] = stickPwm(2 * p.throttle - 1);
    ch[RC_CHANNEL.yaw - 1] = stickPwm(p.yaw);
    ch[RC_CHANNEL.mode - 1] = mode?.pwmUs ?? 1000;
    ch[RC_CHANNEL.arm - 1] = p.buttons.arm ? 2000 : 1000;
    return ch;
  },
};
