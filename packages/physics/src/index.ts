// Rigid body, force sources, ground contact, battery. No I/O, no wall clock.
// Contracts: docs/07-architecture.md section 3.

export type { ActuatorId, Mat3, SimModel, Vec3 } from "@drone-sim/design";
export type { BatteryState } from "./battery.js";
export { interpolate } from "./curve.js";
export {
  type Environment,
  STANDARD_ENVIRONMENT,
  STANDARD_GRAVITY_MPS2,
  STICTION_TOLERANCE_MPS,
} from "./forces.js";
export {
  add,
  cross,
  type Quat,
  quatFromAxisAngle,
  rotate,
  rotateInverse,
  sub,
} from "./math.js";
export {
  type ActuatorCommands,
  checkSimModel,
  type InitialState,
  type Physics,
  PhysicsInvalidError,
  RigidBodyPhysics,
  type TruthState,
} from "./rigid-body.js";
