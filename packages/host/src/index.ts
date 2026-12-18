// Simulation host: session and gateway. See docs/07-architecture.md sections 4 and 8.
export {
  type ContactReport,
  CRASH_GEAR_SPEED_MPS,
  contactReports,
  crashReason,
} from "./crash.js";
export {
  compileExampleAircraft,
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
  type CheckPart,
  type HoverPhase,
  HoverScript,
  type HoverScriptOptions,
  type PilotSource,
  type StickCheck,
} from "./pilot.js";
export { XWING_REST_HEIGHT_M, XWING_SPAWN, XWING_TAILSITTER } from "./xwing-tailsitter.js";
