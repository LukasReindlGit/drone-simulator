// WebSocket protocol v1 (docs/07-architecture.md section 4, "Browser transport"): one WebSocket,
// JSON text messages, each with `"v"` (the protocol version) and `"type"`. Field names are
// snake_case on the wire, as in the architecture's examples. Units: SI; positions and attitude
// in the NED world, the attitude as the unit quaternion [w, x, y, z] that rotates body (FRD)
// vectors into NED (docs/07-architecture.md section 5).
import type { PilotInput } from "./pilot.js";

export const PROTOCOL_VERSION = 1;

export type Vec3 = readonly [number, number, number];
/** Unit quaternion [w, x, y, z]. */
export type Quat = readonly [number, number, number, number];

/** The session's states (`SessionState.kind` of the host), as the browser sees them. */
export const SESSION_STATES = [
  "idle",
  "starting",
  "waiting_for_firmware",
  "flying",
  "crashed",
  "failed",
] as const;
export type SessionStateName = (typeof SESSION_STATES)[number];

/** host → browser, about 60 Hz of simulation time while flying. */
export interface StateMessage {
  v: typeof PROTOCOL_VERSION;
  type: "state";
  /** Simulation time, s. */
  t: number;
  /** CG position in the NED world, m. */
  pos_ned: Vec3;
  q_ned_frd: Quat;
  /** Actuator commands in the order of the aircraft message's `motors`, 0..1. */
  motors: number[];
  /** Real-time factor (simulation seconds per wall-clock second), null before it is measured. */
  rtf: number | null;
  /** CG velocity in the NED world, m/s (#22: the HUD's speed). Optional for older hosts. */
  vel_ned?: Vec3;
  /**
   * The flaps' servo commands from the firmware, -1..1 (0 neutral), in the order of the aircraft
   * message's `flaps` (#35). Left out for an aircraft without flaps and by older hosts.
   */
  flap_commands?: number[];
  /**
   * Where the servos have moved the flaps, rad, in the same order: positive is right-handed about
   * the hinge line from root (`root_le`) to tip (`tip_le`). Left out like `flap_commands`.
   */
  flap_angles?: number[];
}

/** browser → host, about 50 Hz. `seq` grows by one per message; the host drops old ones. */
export interface PilotMessage extends PilotInput {
  v: typeof PROTOCOL_VERSION;
  type: "pilot";
  seq: number;
}

/** host → browser, on change (and to a browser that has just connected). */
export interface SessionMessage {
  v: typeof PROTOCOL_VERSION;
  type: "session";
  state: SessionStateName;
  /** Why the session crashed or failed, for people. */
  detail?: string;
  /** From the firmware's MAVLink heartbeat; null while unknown. */
  armed: boolean | null;
  /** The firmware's flight mode name; null while unknown. */
  mode: string | null;
  /**
   * Whether the firmware's pre-arm checks pass (MAVLink SYS_STATUS), so the arm switch will arm;
   * null while unknown (#22). Optional for older hosts.
   */
  ready_to_arm?: boolean | null;
  /** The firmware's newest status text, e.g. why it refused to arm (#22). Optional. */
  text?: string;
}

/**
 * browser → host: start the flight over, the aircraft back on its pad with a freshly started
 * firmware (#22: "reset after a crash"). Allowed in any session state.
 */
export interface ResetMessage {
  v: typeof PROTOCOL_VERSION;
  type: "reset";
}

/** One wing as its four corners in the body frame (FRD, m): leading and trailing edge, root and tip. */
export interface WingShape {
  id: string;
  root_le: Vec3;
  root_te: Vec3;
  tip_le: Vec3;
  tip_te: Vec3;
}

/** One motor: where it is, which way it pushes the airframe, and which way it spins. */
export interface MotorShape {
  id: string;
  /** Position in the body frame (FRD), m. */
  pos: Vec3;
  /** Unit vector in the body frame: the direction of the thrust. */
  axis: Vec3;
  spin: 1 | -1;
  /** Propeller diameter, m (the part's own); left out when unknown (the browser guesses). */
  prop_diameter?: number;
}

/** A round fuselage: a cylinder between two points on body x (FRD, m) with its diameter, m. */
export interface FuselageShape {
  nose: Vec3;
  tail: Vec3;
  diameter: number;
}

/**
 * A flap as its four corners in the body frame (FRD, m), like a wing whose leading edge is the
 * hinge line, and the wing it belongs to (`WingShape.id`).
 */
export interface FlapShape extends WingShape {
  wing: string;
}

/** Which aero bake the flight uses (#15, docs/08-aerodynamics-and-mass.md). */
export interface AeroInfo {
  /** `quick` or `full` bake; `none`: no bake, the aircraft flies without aerodynamics. */
  level: "none" | "quick" | "full";
  /** Baked for another skeleton or by an older method: flown anyway, but out of date. */
  stale: boolean;
  /** The solver that made the tables, e.g. `quick:xfoil6.99+avl3.52:strips-2`. */
  solver?: string;
}

const AERO_LEVELS: readonly AeroInfo["level"][] = ["none", "quick", "full"];

/** host → browser, when the aircraft loaded changes (and to a browser that has just connected). */
export interface AircraftMessage {
  v: typeof PROTOCOL_VERSION;
  type: "aircraft";
  name: string;
  /** The CG in the body frame (FRD, m, origin at the nose datum): what `StateMessage.pos_ned` is. */
  cg: Vec3;
  wings: WingShape[];
  /** In the order of `StateMessage.motors`. */
  motors: MotorShape[];
  /** Left out for an aircraft without a fuselage of its own (the browser draws a small pod). */
  fuselage?: FuselageShape;
  /** Left out for an aircraft without flaps. */
  flaps?: FlapShape[];
  /** The aero bake in use (#15); left out by hosts that do not say. */
  aero?: AeroInfo;
}

export type HostMessage = StateMessage | SessionMessage | AircraftMessage;
export type BrowserMessage = PilotMessage | ResetMessage;
export type Message = HostMessage | BrowserMessage;

/** A message that is not valid protocol v1. The text says what is wrong. */
export class ProtocolError extends Error {
  constructor(message: string) {
    super(message);
    this.name = "ProtocolError";
  }
}

type Json = Record<string, unknown>;

function object(value: unknown, where: string): Json {
  if (typeof value !== "object" || value === null || Array.isArray(value)) {
    throw new ProtocolError(`${where}: expected an object`);
  }
  return value as Json;
}

function finite(value: unknown, where: string): number {
  if (typeof value !== "number" || !Number.isFinite(value)) {
    throw new ProtocolError(`${where}: expected a finite number`);
  }
  return value;
}

function numbers(value: unknown, n: number, where: string): number[] {
  if (!Array.isArray(value) || value.length !== n) {
    throw new ProtocolError(`${where}: expected ${n} numbers`);
  }
  return value.map((x, i) => finite(x, `${where}[${i}]`));
}

const vec3 = (value: unknown, where: string): Vec3 => numbers(value, 3, where) as unknown as Vec3;

function str(value: unknown, where: string): string {
  if (typeof value !== "string") throw new ProtocolError(`${where}: expected a string`);
  return value;
}

function list(value: unknown, where: string): unknown[] {
  if (!Array.isArray(value)) throw new ProtocolError(`${where}: expected a list`);
  return value;
}

function finiteList(value: unknown, where: string): number[] {
  return list(value, where).map((x, i) => finite(x, `${where}[${i}]`));
}

/** Parses the text of one message; throws `ProtocolError` if it is not a valid v1 message. */
export function parseMessage(text: string): Message {
  let json: unknown;
  try {
    json = JSON.parse(text);
  } catch {
    throw new ProtocolError("not JSON");
  }
  const m = object(json, "message");
  if (m.v !== PROTOCOL_VERSION) {
    throw new ProtocolError(`unsupported protocol version ${JSON.stringify(m.v)}, expected 1`);
  }
  switch (m.type) {
    case "state": {
      const rtf = m.rtf === null ? null : finite(m.rtf, "rtf");
      return {
        v: PROTOCOL_VERSION,
        type: "state",
        t: finite(m.t, "t"),
        pos_ned: vec3(m.pos_ned, "pos_ned"),
        q_ned_frd: numbers(m.q_ned_frd, 4, "q_ned_frd") as unknown as Quat,
        motors: list(m.motors, "motors").map((x, i) => finite(x, `motors[${i}]`)),
        rtf,
        ...(m.vel_ned === undefined ? {} : { vel_ned: vec3(m.vel_ned, "vel_ned") }),
        ...(m.flap_commands === undefined
          ? {}
          : { flap_commands: finiteList(m.flap_commands, "flap_commands") }),
        ...(m.flap_angles === undefined
          ? {}
          : { flap_angles: finiteList(m.flap_angles, "flap_angles") }),
      };
    }
    case "reset":
      return { v: PROTOCOL_VERSION, type: "reset" };
    case "pilot": {
      const buttons = object(m.buttons, "buttons");
      if (typeof buttons.arm !== "boolean")
        throw new ProtocolError("buttons.arm: expected a boolean");
      const mode = finite(buttons.mode, "buttons.mode");
      if (!Number.isInteger(mode) || mode < 0) {
        throw new ProtocolError("buttons.mode: expected a non-negative integer");
      }
      return {
        v: PROTOCOL_VERSION,
        type: "pilot",
        seq: finite(m.seq, "seq"),
        roll: finite(m.roll, "roll"),
        pitch: finite(m.pitch, "pitch"),
        yaw: finite(m.yaw, "yaw"),
        throttle: finite(m.throttle, "throttle"),
        buttons: { arm: buttons.arm, mode },
      };
    }
    case "session": {
      const state = m.state;
      if (!SESSION_STATES.includes(state as SessionStateName)) {
        throw new ProtocolError(`state: unknown session state ${JSON.stringify(state)}`);
      }
      if (m.armed !== null && typeof m.armed !== "boolean") {
        throw new ProtocolError("armed: expected a boolean or null");
      }
      if (m.mode !== null && typeof m.mode !== "string") {
        throw new ProtocolError("mode: expected a string or null");
      }
      const ready = m.ready_to_arm;
      if (ready !== undefined && ready !== null && typeof ready !== "boolean") {
        throw new ProtocolError("ready_to_arm: expected a boolean or null");
      }
      return {
        v: PROTOCOL_VERSION,
        type: "session",
        state: state as SessionStateName,
        ...(m.detail === undefined ? {} : { detail: str(m.detail, "detail") }),
        armed: m.armed,
        mode: m.mode,
        ...(ready === undefined ? {} : { ready_to_arm: ready }),
        ...(m.text === undefined ? {} : { text: str(m.text, "text") }),
      };
    }
    case "aircraft": {
      const wing = (w: unknown, where: string): WingShape => {
        const o = object(w, where);
        return {
          id: str(o.id, `${where}.id`),
          root_le: vec3(o.root_le, `${where}.root_le`),
          root_te: vec3(o.root_te, `${where}.root_te`),
          tip_le: vec3(o.tip_le, `${where}.tip_le`),
          tip_te: vec3(o.tip_te, `${where}.tip_te`),
        };
      };
      let fuselage: FuselageShape | undefined;
      if (m.fuselage !== undefined) {
        const o = object(m.fuselage, "fuselage");
        const diameter = finite(o.diameter, "fuselage.diameter");
        if (!(diameter > 0))
          throw new ProtocolError("fuselage.diameter: expected a positive number");
        fuselage = {
          nose: vec3(o.nose, "fuselage.nose"),
          tail: vec3(o.tail, "fuselage.tail"),
          diameter,
        };
      }
      let aero: AeroInfo | undefined;
      if (m.aero !== undefined) {
        const o = object(m.aero, "aero");
        const level = AERO_LEVELS.find((l) => l === o.level);
        if (level === undefined) {
          throw new ProtocolError(`aero.level: expected one of ${AERO_LEVELS.join(", ")}`);
        }
        if (typeof o.stale !== "boolean") throw new ProtocolError("aero.stale: expected a boolean");
        aero = {
          level,
          stale: o.stale,
          ...(o.solver === undefined ? {} : { solver: str(o.solver, "aero.solver") }),
        };
      }
      return {
        v: PROTOCOL_VERSION,
        type: "aircraft",
        name: str(m.name, "name"),
        cg: vec3(m.cg, "cg"),
        wings: list(m.wings, "wings").map((w, i) => wing(w, `wings[${i}]`)),
        ...(fuselage === undefined ? {} : { fuselage }),
        ...(aero === undefined ? {} : { aero }),
        ...(m.flaps === undefined
          ? {}
          : {
              flaps: list(m.flaps, "flaps").map((f, i): FlapShape => {
                const where = `flaps[${i}]`;
                return { ...wing(f, where), wing: str(object(f, where).wing, `${where}.wing`) };
              }),
            }),
        motors: list(m.motors, "motors").map((x, i): MotorShape => {
          const o = object(x, `motors[${i}]`);
          if (o.spin !== 1 && o.spin !== -1) {
            throw new ProtocolError(`motors[${i}].spin: expected 1 or -1`);
          }
          const motor: MotorShape = {
            id: str(o.id, `motors[${i}].id`),
            pos: vec3(o.pos, `motors[${i}].pos`),
            axis: vec3(o.axis, `motors[${i}].axis`),
            spin: o.spin,
          };
          if (o.prop_diameter !== undefined) {
            const d = finite(o.prop_diameter, `motors[${i}].prop_diameter`);
            if (!(d > 0)) {
              throw new ProtocolError(`motors[${i}].prop_diameter: expected a positive number`);
            }
            motor.prop_diameter = d;
          }
          return motor;
        }),
      };
    }
    default:
      throw new ProtocolError(`unknown message type ${JSON.stringify(m.type)}`);
  }
}

/** The text of one message. Throws `ProtocolError` for a value JSON cannot carry (NaN, ∞). */
export function encodeMessage(message: Message): string {
  // JSON turns NaN and ∞ into null: refuse them here, where the cause is known.
  const text = JSON.stringify(message, (key, value: unknown) => {
    if (typeof value === "number" && !Number.isFinite(value)) {
      throw new ProtocolError(`${key || "message"}: non-finite number`);
    }
    return value;
  });
  return text;
}
