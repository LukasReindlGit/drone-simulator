import type { AircraftMessage } from "@drone-sim/protocol";
import { Box3, CapsuleGeometry, Color, Mesh, type MeshToonMaterial } from "three";
import { describe, expect, test } from "vitest";
import { AircraftView } from "./aircraft-view.js";
import { PALETTE } from "./theme.js";

const WING = {
  id: "tail_1",
  root_le: [-0.44, 0.035, 0.035],
  root_te: [-0.5, 0.035, 0.035],
  tip_le: [-0.44, 0.1, 0.1],
  tip_te: [-0.5, 0.1, 0.1],
} as const;

const MESSAGE: AircraftMessage = {
  v: 1,
  type: "aircraft",
  name: "t",
  cg: [-0.25, 0, 0],
  wings: [WING],
  motors: [],
  fuselage: { nose: [0, 0, 0], tail: [-0.5, 0, 0], diameter: 0.1 },
  flaps: [
    {
      ...WING,
      id: "flap_1",
      wing: "tail_1",
      root_le: [-0.47, 0.035, 0.035],
      tip_le: [-0.47, 0.1, 0.1],
    },
  ],
};

/** The top-level meshes of the view (outlines are their children) whose colour is `name`. */
function meshesIn(view: AircraftView, name: keyof typeof PALETTE): Mesh[] {
  const color = new Color(PALETTE[name]);
  return view.group.children.filter(
    (o): o is Mesh => o instanceof Mesh && (o.material as MeshToonMaterial).color.equals(color),
  );
}

describe("AircraftView", () => {
  test("draws the aircraft's own fuselage: its length and diameter, centred between its ends", () => {
    const view = new AircraftView();
    view.setAircraft(MESSAGE);
    const body = view.group.children.find(
      (o): o is Mesh => o instanceof Mesh && o.geometry instanceof CapsuleGeometry,
    );
    expect(body).toBeDefined();
    const box = new Box3().setFromBufferAttribute(body?.geometry.getAttribute("position") as never);
    const size = box.getSize(box.min.clone());
    // Body x is render -z (nedToThree: x = East, y = Up, z = South; FRD at identity is NED).
    expect(size.z).toBeCloseTo(0.5, 6);
    expect(size.x).toBeCloseTo(0.1, 2);
    expect(size.y).toBeCloseTo(0.1, 2);
    // Centred at body x = -0.25, which is the CG: the group's origin.
    const centre = box.getCenter(box.min.clone());
    expect(centre.length()).toBeLessThan(1e-6);
    // The nose and tail are among the points that can touch the ground.
    expect(view.pointsFromCg).toContainEqual([0.25, 0, 0]);
    expect(view.pointsFromCg).toContainEqual([-0.25, 0, 0]);
  });

  test("draws each propeller at the diameter in the aircraft message", () => {
    const view = new AircraftView();
    view.setAircraft({
      ...MESSAGE,
      motors: [
        { id: "m1", pos: [-0.5, 0.1, 0.1], axis: [1, 0, 0], spin: 1, prop_diameter: 0.1016 },
        { id: "m2", pos: [-0.5, -0.1, 0.1], axis: [1, 0, 0], spin: -1, prop_diameter: 0.2 },
      ],
    });
    expect(view.propRadiiM).toEqual([0.0508, 0.1]);
    // The faint disc of the first motor spans the same radius.
    const discs = view.group.children.filter(
      (o): o is Mesh => o instanceof Mesh && o.geometry.type === "CircleGeometry",
    );
    expect(discs).toHaveLength(2);
    const box = new Box3().setFromBufferAttribute(
      discs[0]?.geometry.getAttribute("position") as never,
    );
    // The disc lies flat in x/z before the mesh is turned onto the thrust axis.
    expect(box.getSize(box.min.clone()).x).toBeCloseTo(0.1016, 6);
  });

  test("lower wing panels are a different shade from upper ones", () => {
    const view = new AircraftView();
    view.setAircraft({
      ...MESSAGE,
      wings: [WING, { ...WING, id: "low", tip_le: [-0.44, 0.1, -0.1], tip_te: [-0.5, 0.1, -0.1] }],
    });
    // Top is body −z: WING's tip is at z = +0.1 (below), "low" at −0.1 (above).
    expect(meshesIn(view, "aircraftAccent")).toHaveLength(1);
    expect(meshesIn(view, "aircraftLower")).toHaveLength(1);
  });

  test("draws each flap in the flap colour, and none without flaps", () => {
    const view = new AircraftView();
    view.setAircraft(MESSAGE);
    const flapColor = new Color(PALETTE.aircraftFlap);
    const flapMeshes = view.flaps.flatMap((f) =>
      f.pivot.children.filter(
        (o): o is Mesh =>
          o instanceof Mesh && (o.material as MeshToonMaterial).color.equals(flapColor),
      ),
    );
    expect(flapMeshes).toHaveLength(1);
    const { flaps: _, fuselage: __, ...bare } = MESSAGE;
    view.setAircraft(bare);
    expect(view.flaps).toHaveLength(0);
    // Without a fuselage, the small pod from the nose datum to the wing root's trailing edge.
    const pod = view.group.children.find(
      (o): o is Mesh => o instanceof Mesh && o.geometry instanceof CapsuleGeometry,
    );
    const box = new Box3().setFromBufferAttribute(pod?.geometry.getAttribute("position") as never);
    expect(box.getSize(box.min.clone()).z).toBeCloseTo(0.5, 6);
  });

  test("a flap turns about its hinge line by the pose's angle (#35)", () => {
    const view = new AircraftView();
    view.setAircraft(MESSAGE);
    const box = () => {
      view.group.updateMatrixWorld(true);
      return new Box3().setFromObject(view.flaps[0]?.pivot.children[0] as Mesh);
    };
    view.setPose({ posNed: [0, 0, 0], qNedFrd: [1, 0, 0, 0], motors: [] });
    const neutral = box();
    // The pivot sits on the hinge's root: body [-0.47, 0.035, 0.035] from the CG at x = -0.25,
    // in render axes (x = East = body y, y = Up = -body z, z = South = -body x).
    const p = view.flaps[0]?.pivot.position;
    expect([p?.x, p?.y, p?.z].map((v) => Number(v?.toFixed(9)))).toEqual([0.035, -0.035, 0.22]);
    // Hinge from root to tip along body (0, 1, 1)/√2; +0.5 rad is right-handed about it: the
    // trailing edge (body -x of the hinge) moves along ĥ × (-x̂) = (0, -1, 1)/√2, i.e. towards
    // body +z, which is render -y (down).
    view.setPose({ posNed: [0, 0, 0], qNedFrd: [1, 0, 0, 0], motors: [], flaps: [0.5] });
    expect(box().min.y).toBeLessThan(neutral.min.y - 0.005);
    // Back to neutral.
    view.setPose({ posNed: [0, 0, 0], qNedFrd: [1, 0, 0, 0], motors: [], flaps: [0] });
    expect(box().min.y).toBeCloseTo(neutral.min.y, 9);
  });
});
