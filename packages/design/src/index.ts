// Skeleton templates, mass properties, SimModel compiler. No I/O. See docs/07-architecture.md.

export {
  maxLiftCoefficient,
  neutralPointX,
  type StaticMargin,
  smallestStaticMargin,
  stallSpeedMps,
} from "./aero-analysis.js";
export {
  type AeroGrid,
  type AeroReference,
  type AeroTables,
  COEFFICIENTS,
  type CoefficientName,
  checkTables,
} from "./aero-tables.js";
export {
  type CompiledAircraft,
  type CompileOptions,
  cgInsideRotors,
  compileAircraft,
  compileSimModel,
  type DesignWarning,
  designWarnings,
  thrustToWeight,
} from "./compile.js";
export { flapActuators, type PanelGeometry, panelGeometry } from "./flaps.js";
export {
  aircraftMass,
  combineMass,
  cuboidMass,
  fileStructureMass,
  type MassProperties,
  type MountMass,
  mountMasses,
  pointMass,
  rotationFromDeg,
} from "./mass.js";
export {
  slipstreamRadiusM,
  slipstreamVelocityRatio,
  washedAreas,
  wingAreaM2,
} from "./prop-wash.js";
export {
  type RotorCurves,
  rotorCurves,
  SINGLE_POINT_THRUST_EXPO,
  torqueConstantNmPerA,
} from "./propulsion.js";
export type {
  ActuatorId,
  AeroModel,
  BatteryModel,
  ContactPoint,
  Curve,
  FlapActuator,
  Mat3,
  Rotor,
  SimModel,
  Vec3,
  WashedArea,
} from "./sim-model.js";
export {
  expandSkeleton,
  type Flap,
  type FlapSlot,
  type Fuselage,
  type LoadedAircraft,
  loadAircraft,
  type MotorSlot,
  type Skeleton,
  type SkeletonContact,
  type Slot,
  type Wing,
} from "./templates.js";
