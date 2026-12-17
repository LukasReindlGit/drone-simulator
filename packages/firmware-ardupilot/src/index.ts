// ArduPilot FirmwareProfile and FirmwareLink. The only place for firmware specifics.
// docs/07-architecture.md sections 3 and 4.
export {
  ArduPilotJsonLink,
  type ArduPilotLinkOptions,
  type Classification,
  classifyFrame,
  DEFAULT_TIMEOUT_MS,
  type LinkStats,
} from "./ardupilot-link.js";
export {
  actuatorToThrust,
  bodyToCopterFrame,
  COPTER_TAILSITTER,
  checkQuadXTailsitter,
  type FirmwareProfile,
  hoverCommand,
  hoverThrottle,
  MODE_SWITCH,
  MOTOR_MODEL,
  PLANE_MODE,
  QUAD_X_MOTORS,
  RC_CHANNEL,
} from "./copter-tailsitter.js";
export { FakeFirmware, type FakeFirmwareOptions, type FakeReply } from "./fake-firmware.js";
export { encodeReply, MAX_RC_CHANNELS } from "./json-reply.js";
export {
  type FirmwareFrame,
  type FirmwareLink,
  LinkClosedError,
  type LinkEvent,
  NonFiniteValueError,
  type RcChannels,
} from "./link.js";
export {
  crcX25,
  decodeHeartbeat,
  decodeStatusText,
  type FirmwareStatus,
  type Heartbeat,
  type MavlinkMessage,
  MavlinkParser,
  MavlinkStatusClient,
} from "./mavlink-status.js";
export {
  type OutputChannel,
  type OutputMap,
  pwmToActuators,
  validateOutputMap,
} from "./outputs.js";
export { formatParamFile, type ParamSet } from "./params.js";
export {
  decodeServoPacket,
  FDM_PORT,
  SERVO_MAGIC_16,
  SERVO_MAGIC_32,
  type ServoPacket,
} from "./servo-packet.js";
export { type Datagram, type DatagramTransport, openUdpTransport } from "./transport.js";
