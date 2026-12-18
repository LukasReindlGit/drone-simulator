// Mass properties: total mass, centre of gravity and inertia tensor of an aircraft, summed from
// the parts at their mounts on top of an optional structure contribution (the mass bake's result,
// docs/08-aerodynamics-and-mass.md). Body frame FRD, origin at the nose datum, SI units. No I/O.
import { AircraftFileError } from "@drone-sim/aircraft";
import type { Mat3, Vec3 } from "./sim-model.js";
import type { LoadedAircraft } from "./templates.js";

/** Mass, centre of mass and inertia of a body or of several bodies together. */
export interface MassProperties {
  massKg: number;
  /** Centre of mass, m, FRD from the design datum. */
  cgBody: Vec3;
  /** Inertia tensor in kg·m² about `cgBody`, FRD axes. */
  inertiaBody: Mat3;
}

/** What one mount contributes. */
export interface MountMass extends MassProperties {
  mountId: string;
}

const ZERO3: Mat3 = [
  [0, 0, 0],
  [0, 0, 0],
  [0, 0, 0],
];

function mulMat(a: Mat3, b: Mat3): Mat3 {
  const row = (r: Vec3): Vec3 => [
    r[0] * b[0][0] + r[1] * b[1][0] + r[2] * b[2][0],
    r[0] * b[0][1] + r[1] * b[1][1] + r[2] * b[2][1],
    r[0] * b[0][2] + r[1] * b[1][2] + r[2] * b[2][2],
  ];
  return [row(a[0]), row(a[1]), row(a[2])];
}

function transpose(a: Mat3): Mat3 {
  return [
    [a[0][0], a[1][0], a[2][0]],
    [a[0][1], a[1][1], a[2][1]],
    [a[0][2], a[1][2], a[2][2]],
  ];
}

function addVec(a: Vec3, b: Vec3): Vec3 {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

function addMat(a: Mat3, b: Mat3): Mat3 {
  return [addVec(a[0], b[0]), addVec(a[1], b[1]), addVec(a[2], b[2])];
}

/** m·((d·d)·E - d·dᵀ): the inertia of a point mass m at offset d, about the origin. */
function offsetInertia(m: number, d: Vec3): Mat3 {
  const [x, y, z] = d;
  return [
    [m * (y * y + z * z), -m * x * y, -m * x * z],
    [-m * x * y, m * (x * x + z * z), -m * y * z],
    [-m * x * z, -m * y * z, m * (x * x + y * y)],
  ];
}

/**
 * Rotation matrix from a part's own frame to the body frame for `rotation_deg = [roll, pitch,
 * yaw]`: R = Rz(yaw)·Ry(pitch)·Rx(roll), the aerospace Z-Y-X (yaw, pitch, roll) sequence, as for
 * an aircraft's attitude (Stevens, Lewis, Johnson, "Aircraft Control and Simulation", 3rd ed.,
 * section 1.3). Here the "aircraft" is the part and the reference frame is the body frame.
 */
export function rotationFromDeg(rotationDeg: Vec3): Mat3 {
  const rad = Math.PI / 180;
  const [phi, theta, psi] = [rotationDeg[0] * rad, rotationDeg[1] * rad, rotationDeg[2] * rad];
  const [cf, sf] = [Math.cos(phi), Math.sin(phi)];
  const [ct, st] = [Math.cos(theta), Math.sin(theta)];
  const [cp, sp] = [Math.cos(psi), Math.sin(psi)];
  return [
    [ct * cp, sf * st * cp - cf * sp, cf * st * cp + sf * sp],
    [ct * sp, sf * st * sp + cf * cp, cf * st * sp - sf * cp],
    [-st, sf * ct, cf * ct],
  ];
}

/** A point mass: all mass at one point, no inertia about it. */
export function pointMass(massKg: number, positionBody: Vec3): MassProperties {
  return { massKg, cgBody: positionBody, inertiaBody: ZERO3 };
}

/**
 * A solid cuboid of uniform density, `sizeM` = length (part x), width (part y), height (part z),
 * centred at `positionBody` and turned by `rotation` (part frame → body frame). About its centre
 * and its own axes I = m/12·diag(w² + h², l² + h², l² + w²) (Meriam, Kraige, "Engineering
 * Mechanics: Dynamics", table D/4, rectangular parallelepiped); in the body frame R·I·Rᵀ.
 * Named approximation: a part is a uniform box. A LiPo pack nearly is; for a motor or a flight
 * controller it is only the order of magnitude.
 */
export function cuboidMass(
  massKg: number,
  sizeM: Vec3,
  positionBody: Vec3,
  rotation: Mat3 = rotationFromDeg([0, 0, 0]),
): MassProperties {
  const [l, w, h] = sizeM;
  const own: Mat3 = [
    [(massKg * (w * w + h * h)) / 12, 0, 0],
    [0, (massKg * (l * l + h * h)) / 12, 0],
    [0, 0, (massKg * (l * l + w * w)) / 12],
  ];
  return {
    massKg,
    cgBody: positionBody,
    inertiaBody: mulMat(mulMat(rotation, own), transpose(rotation)),
  };
}

/**
 * Several bodies as one: m = Σ mᵢ, c = Σ mᵢ·cᵢ / m, and each inertia moved to the common centre
 * of mass by the parallel axis theorem, I = Σ (Iᵢ + mᵢ·((d·d)·E - d·dᵀ)) with d = cᵢ - c (Meriam,
 * Kraige, "Engineering Mechanics: Dynamics", section 7/7, products and moments of inertia).
 * Throws for an empty list or a total mass that is not positive.
 */
export function combineMass(bodies: readonly MassProperties[]): MassProperties {
  const massKg = bodies.reduce((sum, b) => sum + b.massKg, 0);
  if (!(massKg > 0)) throw new RangeError("the total mass must be positive");
  const moment = (k: 0 | 1 | 2) => bodies.reduce((sum, b) => sum + b.massKg * b.cgBody[k], 0);
  const cgBody: Vec3 = [moment(0) / massKg, moment(1) / massKg, moment(2) / massKg];
  const inertiaBody = bodies.reduce((sum, b) => {
    const d: Vec3 = [b.cgBody[0] - cgBody[0], b.cgBody[1] - cgBody[1], b.cgBody[2] - cgBody[2]];
    return addMat(sum, addMat(b.inertiaBody, offsetInertia(b.massKg, d)));
  }, ZERO3);
  return { massKg, cgBody, inertiaBody };
}

/**
 * The mass each mount contributes. A part with a size is a uniform cuboid (`cuboidMass`), one
 * without a point mass. A free mount places the part's centre at `position_m`, turned by
 * `rotation_deg` (`rotationFromDeg`); a slot places it at the slot's position, aligned with the
 * body axes.
 */
export function mountMasses(loaded: LoadedAircraft): MountMass[] {
  const { aircraft, skeleton } = loaded;
  return aircraft.mounts.map((mount, i) => {
    const part = aircraft.parts[mount.part];
    const slot = skeleton.slots.find((s) => s.id === mount.slot);
    const position = mount.position_m ?? slot?.positionBody;
    if (part === undefined || position === undefined) {
      // loadAircraft has rejected both already; this only satisfies the types.
      throw new AircraftFileError([{ path: `mounts[${i}]`, message: "cannot place this mount" }]);
    }
    const body =
      part.size_m === undefined
        ? pointMass(part.mass_kg, position)
        : cuboidMass(
            part.mass_kg,
            part.size_m,
            position,
            rotationFromDeg(mount.rotation_deg ?? [0, 0, 0]),
          );
    return { mountId: mount.id, ...body };
  });
}

/**
 * The structure contribution entered by hand in the aircraft file (`structure`), if there is one.
 * Without `inertia_kg_m2` it is a point mass at `cg_m` (named approximation: the structure's own
 * inertia, mostly the wings', is then missing).
 */
export function fileStructureMass(loaded: LoadedAircraft): MassProperties | undefined {
  const s = loaded.aircraft.structure;
  if (s === undefined) return undefined;
  if (s.inertia_kg_m2 === undefined) return pointMass(s.mass_kg, s.cg_m);
  return { massKg: s.mass_kg, cgBody: s.cg_m, inertiaBody: s.inertia_kg_m2 };
}

/**
 * Total mass, CG and inertia of the aircraft: every mounted part, plus the printed structure if
 * it is given. Parts that are listed but not mounted do not count.
 */
export function aircraftMass(loaded: LoadedAircraft, structure?: MassProperties): MassProperties {
  const bodies: MassProperties[] = mountMasses(loaded);
  if (structure !== undefined) bodies.push(structure);
  if (bodies.length === 0) {
    throw new AircraftFileError([{ path: "mounts", message: "nothing has mass: no mounts" }]);
  }
  return combineMass(bodies);
}
