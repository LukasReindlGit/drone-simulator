// Rigid body, force sources, ground contact, battery. No I/O, no wall clock.
// Contracts: docs/07-architecture.md section 3.

export type { ActuatorId, FlapActuator, Mat3, SimModel, Vec3 } from "@drone-sim/design";
export {
  airData,
  type Coefficients,
  inducedVelocityMps,
  interpolateTables,
  shiftMoment,
  tableWrench,
  windToBody,
} from "./aero.js";
export type { BatteryState } from "./battery.js";
export { interpolate } from "./curve.js";
export {
  commandedDeflectionRad,
  flapEffectiveness,
  flapLiftSlopePerRad,
  flapMomentSlope,
  flapSource,
  liftSlopePerRad,
  servoStep,
} from "./flap.js";
export {
  type BodyState,
  type Environment,
  ISA_SEA_LEVEL_DENSITY_KG_M3,
  STANDARD_ENVIRONMENT,
  STANDARD_GRAVITY_MPS2,
  STICTION_TOLERANCE_MPS,
  thrustInAxialFlowN,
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
