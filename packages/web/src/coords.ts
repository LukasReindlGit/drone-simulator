// The render world is Three.js: x = East, y = Up, z = South, right-handed
// (docs/07-architecture.md section 5). The simulation is NED/FRD. `nedToThree` is one of the two
// hand-written conversions of that section; it has unit tests against hand calculations.

export type V3 = readonly [number, number, number];
/** Quaternion [w, x, y, z], as in the protocol. */
export type Q4 = readonly [number, number, number, number];
/** Quaternion in Three.js's order [x, y, z, w]. */
export type ThreeQuat = readonly [number, number, number, number];

/**
 * A vector given in the north, east, down axes (or the forward, right, down axes of a body: the
 * same map applies to a body vector so that the rotation below carries it) as the vector with the
 * same direction in the render world's axes: east = x, up = y, south = z.
 *
 *   x = e,  y = -d,  z = -n
 *
 * The matrix has the determinant +1, so the map is a rotation and not a mirror: handedness is kept.
 */
export function nedToThree([n, e, d]: V3): [number, number, number] {
  // `-0` would be a different number to `toEqual`, and means nothing: normalise it.
  return [e, d === 0 ? 0 : -d, n === 0 ? 0 : -n];
}

/**
 * A rotation given as the unit quaternion q (body FRD → NED), as the same rotation between the
 * render world's axes. With R the matrix of `nedToThree`, the rotation R·q·R⁻¹ has the same angle
 * and the axis R·axis: the scalar part stays and the vector part is mapped like a vector.
 *
 * An object whose geometry is given by `nedToThree`-mapped body coordinates and which is turned
 * by this quaternion lands where R·q·(body vector) is. Returned in Three.js's [x, y, z, w] order.
 */
export function nedToThreeQuat([w, x, y, z]: Q4): ThreeQuat {
  const [tx, ty, tz] = nedToThree([x, y, z]);
  return [tx, ty, tz, w];
}
