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
  ARDUPILOT_MOTOR_DEFAULTS,
  actuatorToThrust,
  bodyToCopterFrame,
  COPTER_TAILSITTER,
  checkQuadXTailsitter,
  controlAuthority,
  DEFAULT_RATE_GAINS,
  type FirmwareProfile,
  hoverCommand,
  hoverThrottle,
  MODE_SWITCH,
  type MotorModel,
  motorModel,
  type PerAxis,
  PLANE_MODE,
  QUAD_X_MOTORS,
  type RateGains,
  RC_CHANNEL,
  REFERENCE_AIRFRAME,
  rateGains,
  thrustToActuator,
} from "./copter-tailsitter.js";
export { FakeFirmware, type FakeFirmwareOptions, type FakeReply } from "./fake-firmware.js";
export { encodeReply, MAX_RC_CHANNELS } from "./json-reply.js";
export {
  type FirmwareExit,
  type FirmwareFrame,
  type FirmwareInstance,
  type FirmwareLink,
  LinkClosedError,
  type LinkEvent,
  NonFiniteValueError,
  type RcChannels,
} from "./link.js";
export {
  crcX25,
  decodeHeartbeat,
  decodePrearm,
  decodeStatusText,
  type FirmwareStatus,
  type Heartbeat,
  type MavlinkMessage,
  MavlinkParser,
  MavlinkStatusClient,
  SYS_STATUS_PREARM_CHECK,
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
export { type SitlDockerOptions, sitlDockerArgs } from "./sitl-docker.js";
export { type Datagram, type DatagramTransport, openUdpTransport } from "./transport.js";
export {
  type CopterOutputs,
  checkXTailFlaps,
  dspoilerOutputs,
  flapCommands,
  flapMoment,
  flapTorquePerOutput,
  SERVO_FUNCTION,
  X_TAIL_FLAPS,
  X_TAIL_MIXING,
} from "./x-tail-flaps.js";
