// Skeleton templates, mass properties, SimModel compiler. No I/O. See docs/07-architecture.md.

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
  type RotorCurves,
  rotorCurves,
  SINGLE_POINT_THRUST_EXPO,
  torqueConstantNmPerA,
} from "./propulsion.js";
export type {
  ActuatorId,
  BatteryModel,
  ContactPoint,
  Curve,
  Mat3,
  Rotor,
  SimModel,
  Vec3,
} from "./sim-model.js";
export {
  expandSkeleton,
  type Flap,
  type Fuselage,
  type LoadedAircraft,
  loadAircraft,
  type MotorSlot,
  type Skeleton,
  type SkeletonContact,
  type Wing,
} from "./templates.js";
