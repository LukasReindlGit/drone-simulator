// Rigid body, force sources, ground contact, battery. No I/O, no wall clock.
// Contracts: docs/07-architecture.md section 3.

/** A 3-vector in SI units. The frame (NED or FRD) is named by the field that holds it. */
export type Vec3 = readonly [number, number, number];

/** A unit quaternion, scalar first: [w, x, y, z]. */
export type Quat = readonly [number, number, number, number];

/** Names one actuator of the aircraft, e.g. "motor1", later "elevon_left". */
export type ActuatorId = string;

/** Actuator commands for one physics step: motors 0..1, servos -1..1. */
export type ActuatorCommands = Readonly<Record<ActuatorId, number>>;
