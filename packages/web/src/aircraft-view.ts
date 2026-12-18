// The aircraft as Three.js objects, built from its skeleton (the aircraft message): wings as flat
// quads between their four corners, motors as discs on their thrust axes, the nose datum as a dot.
// The group pivots at the CG, because that is what the state's position is; its children are the
// body-frame points relative to the CG, mapped by `nedToThree` (src/coords.ts).
import type { AircraftMessage } from "@drone-sim/protocol";
import {
  BufferGeometry,
  Color,
  CylinderGeometry,
  DoubleSide,
  Float32BufferAttribute,
  Group,
  Mesh,
  MeshStandardMaterial,
  SphereGeometry,
  Vector3,
} from "three";
import { nedToThree, nedToThreeQuat, type V3 } from "./coords.js";
import type { Pose } from "./interpolation.js";

const WING_COLORS = [0x4f8cff, 0x6fcf97, 0xf2c94c, 0xeb5757];
const MOTOR_IDLE = new Color(0x555555);
const MOTOR_FULL = new Color(0xff7a1a);

/** Radius of a motor disc as a fraction of the aircraft's size: a stand-in for the propeller. */
const MOTOR_RADIUS_FRACTION = 0.12;

export class AircraftView {
  readonly group = new Group();
  /** Largest distance of any skeleton point from the CG, m: scales the camera and the markers. */
  radiusM = 0.5;
  private motors: MeshStandardMaterial[] = [];

  setAircraft(a: AircraftMessage): void {
    for (const child of [...this.group.children]) {
      this.group.remove(child);
      if (child instanceof Mesh) {
        child.geometry.dispose();
        (child.material as MeshStandardMaterial).dispose();
      }
    }
    this.motors = [];
    const rel = (p: V3): [number, number, number] =>
      nedToThree([p[0] - a.cg[0], p[1] - a.cg[1], p[2] - a.cg[2]]);

    let radius = 0;
    const track = (p: V3) => {
      radius = Math.max(radius, Math.hypot(p[0] - a.cg[0], p[1] - a.cg[1], p[2] - a.cg[2]));
    };
    a.wings.forEach((w, i) => {
      const corners = [w.root_le, w.root_te, w.tip_te, w.tip_le];
      for (const c of corners) track(c);
      const g = new BufferGeometry();
      g.setAttribute("position", new Float32BufferAttribute(corners.flatMap(rel), 3));
      g.setIndex([0, 1, 2, 0, 2, 3]);
      g.computeVertexNormals();
      const color = WING_COLORS[i % WING_COLORS.length] ?? 0xffffff;
      this.group.add(
        new Mesh(g, new MeshStandardMaterial({ color, side: DoubleSide, roughness: 0.7 })),
      );
    });

    const motorRadius = Math.max(radius, 0.05) * MOTOR_RADIUS_FRACTION * 2;
    for (const m of a.motors) {
      track(m.pos);
      const material = new MeshStandardMaterial({ color: MOTOR_IDLE, roughness: 0.5 });
      const disc = new Mesh(
        new CylinderGeometry(motorRadius, motorRadius, motorRadius / 6, 24),
        material,
      );
      disc.position.set(...rel(m.pos));
      // A cylinder stands along +y; turn it onto the thrust axis.
      disc.quaternion.setFromUnitVectors(new Vector3(0, 1, 0), new Vector3(...nedToThree(m.axis)));
      this.group.add(disc);
      this.motors.push(material);
    }

    const datum = new Mesh(
      new SphereGeometry(Math.max(radius, 0.05) * 0.04, 12, 8),
      new MeshStandardMaterial({ color: 0xffffff }),
    );
    datum.position.set(...rel([0, 0, 0]));
    this.group.add(datum);
    track([0, 0, 0]);
    this.radiusM = Math.max(radius, 0.05);
  }

  /** Moves the aircraft to the pose and colours each motor by its command. */
  setPose(pose: Pose): void {
    this.group.position.set(...nedToThree(pose.posNed));
    const [x, y, z, w] = nedToThreeQuat(pose.qNedFrd);
    this.group.quaternion.set(x, y, z, w);
    this.motors.forEach((material, i) => {
      const command = Math.min(1, Math.max(0, pose.motors[i] ?? 0));
      material.color.copy(MOTOR_IDLE).lerp(MOTOR_FULL, command);
    });
  }
}
