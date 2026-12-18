// Simulation host: session and gateway. See docs/07-architecture.md sections 4 and 8.
export { type AeroBake, aeroInfo, findAeroBake } from "./aero-bake.js";
export {
  type ContactReport,
  CRASH_GEAR_SPEED_MPS,
  type CrashEvent,
  type CrashThresholds,
  contactReports,
  crashReason,
  DEFAULT_CRASH_THRESHOLDS,
  detectCrash,
} from "./crash.js";
export {
  compileExampleAircraft,
  exampleDir,
  findExampleAeroBake,
  loadExampleAircraft,
  tailsitterRestHeightM,
  tailsitterSpawn,
} from "./example-aircraft.js";
export {
  FirmwareLostError,
  type FreeRunOptions,
  type FreeRunResult,
  runFreeRun,
} from "./free-run.js";
export {
  type AircraftInfo,
  describeAircraft,
  type FirmwareStatus,
  Gateway,
  type GatewayOptions,
  STATE_INTERVAL_S,
  sessionMessage,
  stateMessage,
} from "./gateway.js";
export {
  type Clock,
  MAX_LAG_MS,
  MIN_SLEEP_MS,
  Pacer,
  type PacingMode,
  RTF_WINDOW_MS,
  SYSTEM_CLOCK,
} from "./pacing.js";
export {
  type CheckPart,
  type HoverPhase,
  HoverScript,
  type HoverScriptOptions,
  type PilotSource,
  type StickCheck,
} from "./pilot.js";
export {
  type EventRecord,
  FlightRecorder,
  type FrameRecord,
  fileLogSink,
  type HeaderRecord,
  type LogRecord,
  type LogSink,
  MemoryLogSink,
  sha256Hex,
} from "./recorder.js";
export {
  checkSanity,
  DEFAULT_FIRST_FRAME_TIMEOUT_MS,
  DEFAULT_SANITY_LIMITS,
  type FailureKind,
  type FirmwareLauncher,
  type Flight,
  type SanityLimits,
  Session,
  type SessionFailure,
  type SessionOptions,
  type SessionState,
} from "./session.js";
export {
  DockerSitlLauncher,
  type DockerSitlLauncherOptions,
  type SupervisedProcess,
  superviseProcess,
} from "./sitl-launcher.js";
export { XWING_REST_HEIGHT_M, XWING_SPAWN, XWING_TAILSITTER } from "./xwing-tailsitter.js";
