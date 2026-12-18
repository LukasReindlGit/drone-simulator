// The aircraft as Three.js objects, built from its skeleton (the aircraft message), in the toon
// style of docs/09-art-direction.md: wings as thin outlined slabs between their four corners (the
// ones on the top side in the accent colour, so the pilot can tell top from bottom), flaps as
// slightly thicker slabs in a deeper accent shade that turn about their hinge lines (#35), the
// aircraft's fuselage (or, without one, a small pod from the nose datum back between the wing
// roots), and at each motor a nacelle on its thrust axis with a propeller that turns with its
// command.
//
// The group pivots at the CG, because that is what the state's position is; its children are the
// body-frame points relative to the CG, mapped by `nedToThree` (src/coords.ts).
import type { AircraftMessage } from "@drone-sim/protocol";
import {
  BoxGeometry,
  BufferGeometry,
  CapsuleGeometry,
  CircleGeometry,
  CylinderGeometry,
  DoubleSide,
  Float32BufferAttribute,
  Group,
  Mesh,
  MeshBasicMaterial,
  Quaternion,
  Vector3,
} from "three";
import { nedToThree, nedToThreeQuat, type V3 } from "./coords.js";
import type { Pose } from "./interpolation.js";
import { PALETTE } from "./theme.js";
import { disposeTree, outlined } from "./toon.js";

/** Propeller radius as a fraction of the aircraft's size: only for a host that sends no diameter. */
const PROP_RADIUS_FRACTION = 0.16;
/** Wing slab thickness as a fraction of the mean chord. */
const WING_THICKNESS_FRACTION = 0.08;
/** Flap slab thickness over its wing's: proud of the wing on both sides, so the hinge shows. */
const FLAP_THICKNESS_FACTOR = 1.6;
/** Propeller turns per second at full command: a picture of spinning, not a measurement. */
const PROP_TURNS_AT_FULL = 6;

/** A slab: the quad `corners` (in order round the edge) thickened by `t` along its normal. */
export function slab(corners: readonly V3[], t: number): BufferGeometry {
  const c = corners.map((p) => new Vector3(...p));
  const [a, b, , d] = c as [Vector3, Vector3, Vector3, Vector3];
  const n = new Vector3()
    .subVectors(b, a)
    .cross(new Vector3().subVectors(d, a))
    .normalize()
    .multiplyScalar(t / 2);
  const top = c.map((p) => p.clone().add(n));
  const bottom = c.map((p) => p.clone().sub(n));
  const v = [...top, ...bottom];
  const g = new BufferGeometry();
  g.setAttribute(
    "position",
    new Float32BufferAttribute(
      v.flatMap((p) => [p.x, p.y, p.z]),
      3,
    ),
  );
  // Faces wound outwards: top (0123), bottom (7654), and the four sides.
  g.setIndex([
    0, 1, 2, 0, 2, 3, 4, 6, 5, 4, 7, 6, 0, 4, 5, 0, 5, 1, 1, 5, 6, 1, 6, 2, 2, 6, 7, 2, 7, 3, 3, 7,
    4, 3, 4, 0,
  ]);
  // Flat shading for the toon bands: one normal per face.
  const flat = g.toNonIndexed();
  flat.computeVertexNormals();
  return flat;
}

interface Prop {
  blades: Group;
  disc: MeshBasicMaterial;
  angle: number;
}

export class AircraftView {
  readonly group = new Group();
  /** Largest distance of any skeleton point from the CG, m: scales the camera and the shadow. */
  radiusM = 0.5;
  /** The skeleton's points relative to the CG, body FRD: what touches the ground first. */
  pointsFromCg: V3[] = [];
  /** Drawn propeller radius of each motor, m, in the order of the aircraft message's motors. */
  propRadiiM: number[] = [];
  private props: Prop[] = [];
  /** Each flap's pivot on its hinge line and the hinge axis (unit, render frame), in order. */
  flaps: { pivot: Group; axis: Vector3 }[] = [];

  setAircraft(a: AircraftMessage): void {
    for (const child of [...this.group.children]) {
      this.group.remove(child);
      disposeTree(child);
    }
    this.props = [];
    this.flaps = [];
    const fromCg = (p: V3): V3 => [p[0] - a.cg[0], p[1] - a.cg[1], p[2] - a.cg[2]];
    const rel = (p: V3) => nedToThree(fromCg(p));
    const points: V3[] = [];

    for (const w of a.wings) {
      const corners = [w.root_le, w.root_te, w.tip_te, w.tip_le];
      points.push(...corners.map(fromCg));
      const chord =
        (Math.hypot(...sub(w.root_le, w.root_te)) + Math.hypot(...sub(w.tip_le, w.tip_te))) / 2;
      // The top side is body −z: those wings get the accent colour, the lower ones a paler shade
      // of it, so both X shapes read from the side and from behind.
      const color = w.tip_le[2] + w.tip_te[2] < 0 ? "aircraftAccent" : "aircraftLower";
      this.group.add(
        outlined(slab(corners.map(rel), Math.max(0.004, chord * WING_THICKNESS_FRACTION)), color),
      );
    }

    // Flaps: slabs over their wing's trailing edge, a little thicker than the wing so their
    // outline shows the hinge line, in the flap colour. Each hangs in a pivot on its hinge line
    // (root_le to tip_le), which `setPose` turns by the flap's angle (#35).
    for (const f of a.flaps ?? []) {
      const corners = [f.root_le, f.root_te, f.tip_te, f.tip_le];
      points.push(...corners.map(fromCg));
      const owner = a.wings.find((w) => w.id === f.wing);
      const chord = owner
        ? (Math.hypot(...sub(owner.root_le, owner.root_te)) +
            Math.hypot(...sub(owner.tip_le, owner.tip_te))) /
          2
        : Math.hypot(...sub(f.root_le, f.root_te));
      const t = Math.max(0.004, chord * WING_THICKNESS_FRACTION) * FLAP_THICKNESS_FACTOR;
      const hinge = rel(f.root_le);
      const pivot = new Group();
      pivot.position.set(...hinge);
      pivot.add(
        outlined(
          slab(
            corners.map((c) => sub(rel(c), hinge)),
            t,
          ),
          "aircraftFlap",
        ),
      );
      this.group.add(pivot);
      // nedToThree is a proper rotation, so a right-handed turn about the body hinge axis is a
      // right-handed turn about its image.
      const axis = new Vector3(...nedToThree(sub(f.tip_le, f.root_le))).normalize();
      this.flaps.push({ pivot, axis });
    }

    let radius = Math.max(0.05, ...points.map((p) => Math.hypot(...p)));
    // The body: the aircraft's own fuselage if it has one, else a small pod from the nose datum
    // back to the wings' trailing edge at the root.
    const nose: V3 = a.fuselage ? [...a.fuselage.nose] : [0, 0, 0];
    const tail: V3 = a.fuselage
      ? [...a.fuselage.tail]
      : [Math.min(0, ...a.wings.map((w) => w.root_te[0])), 0, 0];
    const length = Math.max(0.05, Math.hypot(...sub(nose, tail)));
    const bodyRadius = a.fuselage ? a.fuselage.diameter / 2 : Math.max(0.012, radius * 0.07);
    const body = new CapsuleGeometry(bodyRadius, Math.max(0.001, length - 2 * bodyRadius), 6, 16);
    // A capsule stands along +y; lay it from the tail to the nose.
    body.applyQuaternion(
      new Quaternion().setFromUnitVectors(
        new Vector3(0, 1, 0),
        new Vector3(...nedToThree(sub(nose, tail))).normalize(),
      ),
    );
    body.translate(
      ...rel([(nose[0] + tail[0]) / 2, (nose[1] + tail[1]) / 2, (nose[2] + tail[2]) / 2]),
    );
    this.group.add(outlined(body, "aircraftBody"));
    points.push(fromCg(nose), fromCg(tail));

    this.propRadiiM = [];
    for (const m of a.motors) {
      // The part's own propeller diameter from the message; a stand-in only for an old host.
      const propRadius =
        m.prop_diameter !== undefined ? m.prop_diameter / 2 : radius * PROP_RADIUS_FRACTION;
      this.propRadiiM.push(propRadius);
      points.push(fromCg(m.pos));
      const axis = new Vector3(...nedToThree(m.axis)).normalize();
      const turn = new Quaternion().setFromUnitVectors(new Vector3(0, 1, 0), axis);
      const nacelleLength = propRadius * 0.9;
      const nacelle = new CylinderGeometry(propRadius * 0.28, propRadius * 0.32, nacelleLength, 10);
      nacelle.applyQuaternion(turn);
      const at = new Vector3(...rel(m.pos));
      // The nacelle sits behind the propeller plane.
      nacelle.translate(
        ...at
          .clone()
          .addScaledVector(axis, -nacelleLength / 2)
          .toArray(),
      );
      this.group.add(outlined(nacelle, "motor"));

      // The propeller: two blades that turn, and a faint disc that shows the turning.
      const blades = new Group();
      const blade = outlined(
        new BoxGeometry(propRadius * 2, propRadius * 0.04, propRadius * 0.22),
        "prop",
      );
      blades.add(blade);
      blades.quaternion.copy(turn);
      blades.position.copy(at).addScaledVector(axis, propRadius * 0.05);
      const disc = new MeshBasicMaterial({
        color: PALETTE.prop,
        transparent: true,
        opacity: 0,
        side: DoubleSide,
        depthWrite: false,
      });
      const discMesh = new Mesh(new CircleGeometry(propRadius, 24).rotateX(-Math.PI / 2), disc);
      discMesh.quaternion.copy(turn);
      discMesh.position.copy(blades.position);
      this.group.add(blades, discMesh);
      this.props.push({ blades, disc, angle: 0 });
    }

    radius = Math.max(radius, ...points.map((p) => Math.hypot(...p)));
    this.radiusM = radius;
    this.pointsFromCg = points;
  }

  /**
   * Moves the aircraft to the pose, turns each flap about its hinge to its angle and each
   * propeller by its command over `dtS`.
   */
  setPose(pose: Pose, dtS = 0): void {
    this.group.position.set(...nedToThree(pose.posNed));
    const [x, y, z, w] = nedToThreeQuat(pose.qNedFrd);
    this.group.quaternion.set(x, y, z, w);
    this.flaps.forEach((f, i) => {
      f.pivot.quaternion.setFromAxisAngle(f.axis, pose.flaps?.[i] ?? 0);
    });
    this.props.forEach((p, i) => {
      const command = Math.min(1, Math.max(0, pose.motors[i] ?? 0));
      p.angle = (p.angle + command * PROP_TURNS_AT_FULL * 2 * Math.PI * dtS) % (2 * Math.PI);
      const blade = p.blades.children[0];
      if (blade !== undefined) blade.rotation.y = p.angle;
      p.disc.opacity = command > 0.02 ? 0.15 + 0.35 * command : 0;
    });
  }
}

function sub(a: V3, b: V3): [number, number, number] {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}
