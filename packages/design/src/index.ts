// Skeleton templates, mass properties, SimModel compiler. No I/O. See docs/07-architecture.md.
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
  type LoadedAircraft,
  loadAircraft,
  type MotorSlot,
  type Skeleton,
  type Wing,
} from "./templates.js";
