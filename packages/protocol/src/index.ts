// WebSocket message types and protocol version. See docs/07-architecture.md section 4.
export {
  type AircraftMessage,
  type BrowserMessage,
  encodeMessage,
  type FlapShape,
  type FuselageShape,
  type HostMessage,
  type Message,
  type MotorShape,
  type PilotMessage,
  PROTOCOL_VERSION,
  ProtocolError,
  parseMessage,
  type Quat,
  type ResetMessage,
  SESSION_STATES,
  type SessionMessage,
  type SessionStateName,
  type StateMessage,
  type Vec3,
  type WingShape,
} from "./messages.js";
export { NEUTRAL_PILOT, PILOT_TIMEOUT_S, type PilotInput } from "./pilot.js";
