// The four flaps of an X tail on ArduPlane (#35). ArduPlane has no four-surface X-tail mixer, but its
// differential spoilers (SERVOn_FUNCTION 16, 17, 86, 87) give four outputs that each mix roll
// (aileron), pitch (elevator) and yaw (rudder) with their own signs: exactly the four sign patterns
// of an X tail. This file mirrors that output chain of Plane-4.7.3 in a VTOL mode of a tailsitter,
// maps the outputs to the flaps, and works out what the flaps add to the rate controller's control
// authority at hover. Source files are named at each step (ArduPlane/tailsitter.cpp, servos.cpp,
// libraries/SRV_Channel/SRV_Channel.cpp at the pinned release, docker/sitl).
import {
  type BodyState,
  commandedDeflectionRad,
  flapSource,
  type SimModel,
  STANDARD_ENVIRONMENT,
  type Vec3,
} from "@drone-sim/physics";

/** ArduPilot servo output functions (SRV_Channel.h, `SRV_Channel::Function`). */
export const SERVO_FUNCTION = {
  dspoilerLeft1: 16,
  dspoilerRight1: 17,
  dspoilerLeft2: 86,
  dspoilerRight2: 87,
} as const;

/** The rate controller's outputs on the copter frame's axes, -1..1 (motors->get_roll() etc.). */
export interface CopterOutputs {
  roll: number;
  pitch: number;
  yaw: number;
}

/**
 * Parameters of the chain, with the values the profile writes: MIXING_GAIN 0.5 (its default for a
 * quad frame class; Tailsitter's 1.0 applies only to frame class "tailsitter"), MIXING_OFFSET 0,
 * DSPOILR_RUD_RATE 100 %, DSPOILER_OPTS 3 (pitch input and both surfaces on each side for roll:
 * every flap gets roll and pitch), DSPOILER_AILMTCH 100 and no crow flaps.
 */
export const X_TAIL_MIXING = { mixingGain: 0.5, rudderRate: 1 } as const;

const clamp1 = (x: number) => Math.min(1, Math.max(-1, x));

/**
 * The differential spoiler outputs, as fractions of SERVO_MAX (4500 = 1), for given outputs of the
 * copter rate controller in a VTOL mode:
 *
 * 1. Tailsitter::output (tailsitter.cpp): aileron = -yaw, elevator = pitch, rudder = roll (the
 *    copter frame's yaw is the aircraft's negative roll axis, its roll the aircraft's yaw axis),
 *    each times Q_TAILSIT_VT_*_P (default 1) and times the throttle gain scaling of
 *    `speed_scaling` (Q_TAILSIT_GSCMSK 1: hover throttle over throttle, 1 at hover).
 * 2. The same function's elevon mix: elevon_left = g·(elevator - aileron),
 *    elevon_right = g·(elevator + aileron), g = MIXING_GAIN (its headroom limit only bites near
 *    full deflection).
 * 3. Plane::dspoiler_update (servos.cpp), flying wing and full span: both surfaces on a side start
 *    from that side's elevon; a positive rudder is added to the right outer and taken from the
 *    right inner surface, a negative one taken from the left outer and added to the left inner.
 *    Each output is limited to ±SERVO_MAX.
 *
 * `throttleScale` is the gain scaling of step 1 (1 at hover).
 */
export function dspoilerOutputs(
  u: CopterOutputs,
  throttleScale = 1,
): Record<keyof typeof SERVO_FUNCTION, number> {
  const g = X_TAIL_MIXING.mixingGain;
  const aileron = -u.yaw * throttleScale;
  const elevator = u.pitch * throttleScale;
  const rudder = u.roll * throttleScale * X_TAIL_MIXING.rudderRate;
  const left = g * (elevator - aileron);
  const right = g * (elevator + aileron);
  return {
    dspoilerLeft1: clamp1(rudder > 0 ? left : left - rudder),
    dspoilerLeft2: clamp1(rudder > 0 ? left : left + rudder),
    dspoilerRight1: clamp1(rudder > 0 ? right + rudder : right),
    dspoilerRight2: clamp1(rudder > 0 ? right - rudder : right),
  };
}

/**
 * Which output drives which flap of the X tail, and whether the servo is reversed
 * (SERVOn_REVERSED). The template numbers the tail arms like ArduPilot's quad X motors
 * (design/src/templates.ts, `X_ARMS`): flap1 right and below (body +y, +z), flap2 left and above,
 * flap3 left and below, flap4 right and above. A positive flap deflection is right-handed about
 * its hinge from root to tip, which on every arm turns the lift the same way around the body: all
 * four positive give a negative roll moment, and each one's pitch and yaw moments follow the
 * arm's y and z signs. Matching each output's mix of aileron, elevator and rudder to those signs
 * puts the right spoilers on the right arms, the left ones on the left; the rudder's outer surfaces
 * on the lower arms. `x-tail-flaps.test.ts` checks the result with the physics' flap force.
 */
export const X_TAIL_FLAPS = [
  { actuator: "flap1", channel: 1, fn: "dspoilerRight1", reversed: true, y: 1, z: 1 },
  { actuator: "flap2", channel: 2, fn: "dspoilerLeft2", reversed: false, y: -1, z: -1 },
  { actuator: "flap3", channel: 3, fn: "dspoilerLeft1", reversed: false, y: -1, z: 1 },
  { actuator: "flap4", channel: 4, fn: "dspoilerRight2", reversed: true, y: 1, z: -1 },
] as const;

/**
 * Checks that the model's flaps are the X tail's: exactly flap1..4, each behind the CG in its
 * quadrant (`X_TAIL_FLAPS`). A model without flaps passes (the motors alone fly it). Throws with
 * the reason otherwise.
 */
export function checkXTailFlaps(model: SimModel): void {
  const flaps = model.flaps ?? [];
  if (flaps.length === 0) return;
  if (flaps.length !== 4) throw new RangeError(`expected 4 flaps, the model has ${flaps.length}`);
  for (const x of X_TAIL_FLAPS) {
    const f = flaps.find((m) => m.actuatorId === x.actuator);
    if (f === undefined) throw new RangeError(`no flap is driven by ${x.actuator}`);
    const [px, py, pz] = f.forcePointBody;
    const [cx, cy, cz] = model.cgBody;
    if (!(px < cx) || Math.sign(py - cy) !== x.y || Math.sign(pz - cz) !== x.z) {
      throw new RangeError(
        `${x.actuator}: must be behind the CG at body ${x.y > 0 ? "+y" : "-y"}, ${x.z > 0 ? "+z" : "-z"}`,
      );
    }
  }
}

/**
 * Actuator commands (-1..1) of the flaps for the given copter outputs: the output chain
 * (`dspoilerOutputs`), then the servo's reversal and the PWM conversion of SRV_Channel::
 * pwm_from_angle, which the output map (outputs.ts) undoes. With SERVOn_MIN/TRIM/MAX symmetric
 * about trim that is command = ±output.
 */
export function flapCommands(u: CopterOutputs, throttleScale = 1): Record<string, number> {
  const out = dspoilerOutputs(u, throttleScale);
  return Object.fromEntries(
    X_TAIL_FLAPS.map((x) => [x.actuator, (x.reversed ? -1 : 1) * out[x.fn]]),
  );
}

/**
 * The flaps' moment, N·m, body FRD about the CG, for flap commands (`flapCommands`), with the
 * aircraft at `velocityBody` and the motors at `motorCommand`: the physics' own flap source.
 */
export function flapMoment(
  model: SimModel,
  commands: Record<string, number>,
  velocityBody: Vec3,
  motorCommand: number,
): Vec3 {
  const flaps = model.flaps ?? [];
  if (flaps.length === 0) return [0, 0, 0];
  const source = flapSource(flaps, model.rotors, model.cgBody);
  const state: BodyState = {
    positionNed: [0, 0, -10],
    velocityNed: velocityBody,
    attitudeNedFrd: [1, 0, 0, 0],
    angularRateFrd: [0, 0, 0],
  };
  const deflections = flaps.map((f) => commandedDeflectionRad(commands[f.actuatorId] ?? 0, f));
  return source.wrench(
    state,
    model.rotors.map(() => motorCommand),
    STANDARD_ENVIRONMENT,
    deflections,
  ).momentFrd;
}

/** A small rate controller output for the central differences: far from every limit. */
const OUTPUT_STEP = 0.01;

/**
 * The flaps' moment about each copter-frame axis per unit of the rate controller's output on that
 * axis, N·m, at `motorCommand` and `velocityBody`, as a central difference ±`OUTPUT_STEP` (the
 * average of the slopes on each side when the travel is not symmetric). The copter frame's roll,
 * pitch and yaw axes are body z, y and -x (copter-tailsitter.ts, `bodyToCopterFrame`).
 * Named approximation: the air density is the ISA sea level value, like the profile's other
 * hover numbers.
 */
export function flapTorquePerOutput(
  model: SimModel,
  motorCommand: number,
  velocityBody: Vec3 = [0, 0, 0],
): CopterOutputs {
  const axisMoment = (axis: keyof CopterOutputs, m: Vec3) =>
    axis === "roll" ? m[2] : axis === "pitch" ? m[1] : -m[0];
  const slope = (axis: keyof CopterOutputs) => {
    const at = (u: number) => {
      const outputs = { roll: 0, pitch: 0, yaw: 0, [axis]: u };
      return axisMoment(axis, flapMoment(model, flapCommands(outputs), velocityBody, motorCommand));
    };
    return (at(OUTPUT_STEP) - at(-OUTPUT_STEP)) / (2 * OUTPUT_STEP);
  };
  return { roll: slope("roll"), pitch: slope("pitch"), yaw: slope("yaw") };
}
