import { BoxGeometry, Group, Mesh } from "three";
import { describe, expect, test } from "vitest";
import { disposeTree, outlined, outlineMaterialCount } from "./toon.js";

describe("disposeTree", () => {
  test("frees every geometry and material below the root and forgets the outline materials", () => {
    const before = outlineMaterialCount();
    const root = new Group();
    root.add(outlined(new BoxGeometry(1, 1, 1), "aircraftBody"));
    root.add(outlined(new BoxGeometry(1, 1, 1), "aircraftAccent"));
    expect(outlineMaterialCount()).toBe(before + 2);

    let disposed = 0;
    root.traverse((o) => {
      if (!(o instanceof Mesh) || Array.isArray(o.material)) return;
      o.geometry.addEventListener("dispose", () => disposed++);
      o.material.addEventListener("dispose", () => disposed++);
    });

    disposeTree(root);
    // Two meshes, each with an outline child: four geometries and four materials.
    expect(disposed).toBe(8);
    expect(outlineMaterialCount()).toBe(before);
  });
});
