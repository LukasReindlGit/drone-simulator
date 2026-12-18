// The little map the aircraft flies over (#22, docs/09-art-direction.md): a takeoff pad at the
// origin, landmarks for orientation and scale (ring gates, trees, a lighthouse, a small town, a
// pond, hills), a gradient sky with stylised clouds and distance fog in the horizon colour. All
// procedural and original. The ground is the plane NED down = 0 (y = 0), as in the physics.
//
// Positions are given as [north, east] in metres from the pad, the way a pilot thinks of them;
// `at` turns them into the render world (x = East, z = South).
import {
  BackSide,
  BoxGeometry,
  type BufferGeometry,
  CanvasTexture,
  CircleGeometry,
  Color,
  ConeGeometry,
  CylinderGeometry,
  DirectionalLight,
  Fog,
  Group,
  HemisphereLight,
  IcosahedronGeometry,
  LinearMipmapLinearFilter,
  Mesh,
  MeshBasicMaterial,
  MeshToonMaterial,
  type Object3D,
  PCFSoftShadowMap,
  PlaneGeometry,
  RepeatWrapping,
  RingGeometry,
  type Scene,
  ShaderMaterial,
  SphereGeometry,
  SRGBColorSpace,
  TorusGeometry,
  Vector3,
  type WebGLRenderer,
} from "three";
import {
  grassPixels,
  grassRepeat,
  lightPosition,
  qualityFlags,
  shadowFocus,
  snapToTexels,
  sunDirection,
} from "./graphics.js";
import { FOG, GRASS_TEXTURE, PALETTE, type Quality, SHADOWS, SUN } from "./theme.js";
import { MergedScenery, toonMaterial } from "./toon.js";

/** [north, east] → render world [x, z]. */
const at = (north: number, east: number): [number, number] => [east, -north];

/** A ring gate: centre [north, east], height of its centre, ring radius, and which way it faces. */
export interface Gate {
  ne: [number, number];
  heightM: number;
  radiusM: number;
  /** Heading of the gate's opening, rad from north. */
  facingRad: number;
}

/** The ring gates, a course leading north from the pad. */
export const GATES: readonly Gate[] = [
  { ne: [14, 0], heightM: 3, radiusM: 1.6, facingRad: 0 },
  { ne: [28, 7], heightM: 4, radiusM: 1.6, facingRad: 0.5 },
  { ne: [40, -4], heightM: 5, radiusM: 1.6, facingRad: -0.6 },
];

export const LIGHTHOUSE: [number, number] = [58, -38];
export const POND = { ne: [-22, -24] as [number, number], radiusM: 8 };
export const TOWN: readonly { ne: [number, number]; sizeM: number; roof: "roof" | "roofBlue" }[] = [
  { ne: [-14, 26], sizeM: 5, roof: "roof" },
  { ne: [-22, 34], sizeM: 6, roof: "roofBlue" },
  { ne: [-8, 38], sizeM: 4.5, roof: "roofBlue" },
  { ne: [-28, 24], sizeM: 4, roof: "roof" },
  { ne: [-16, 46], sizeM: 5.5, roof: "roof" },
];
/** The pad: a disc of this radius, m. */
export const PAD_RADIUS_M = 1.5;

/** Deterministic pseudo-random numbers (a 32-bit LCG, Numerical Recipes' constants), 0..1. */
function random(seed: number): () => number {
  let s = seed >>> 0;
  return () => {
    s = (Math.imul(s, 1664525) + 1013904223) >>> 0;
    return s / 2 ** 32;
  };
}

/** Tree positions: scattered 12..75 m from the pad, clear of the gates, the pond and the town. */
export function treePositions(count = 26, seed = 7): [number, number][] {
  const r = random(seed);
  const out: [number, number][] = [];
  const clear = (n: number, e: number) =>
    GATES.every((g) => Math.hypot(g.ne[0] - n, g.ne[1] - e) > 5) &&
    Math.hypot(POND.ne[0] - n, POND.ne[1] - e) > POND.radiusM + 3 &&
    TOWN.every((h) => Math.hypot(h.ne[0] - n, h.ne[1] - e) > h.sizeM + 2) &&
    Math.hypot(LIGHTHOUSE[0] - n, LIGHTHOUSE[1] - e) > 7 &&
    out.every(([tn, te]) => Math.hypot(tn - n, te - e) > 4);
  for (let tries = 0; out.length < count && tries < 1000; tries++) {
    const angle = r() * 2 * Math.PI;
    const distance = 12 + r() * 63;
    const n = Math.cos(angle) * distance;
    const e = Math.sin(angle) * distance;
    if (clear(n, e)) out.push([n, e]);
  }
  return out;
}

/** Moves a geometry to [north, east] and a height. */
function place(g: BufferGeometry, ne: [number, number], y: number): BufferGeometry {
  const [x, z] = at(...ne);
  return g.translate(x, y, z);
}

function addTree(s: MergedScenery, ne: [number, number], scale: number, light: boolean): void {
  s.add(
    place(new CylinderGeometry(0.18 * scale, 0.25 * scale, 1.6 * scale, 7), ne, 0.8 * scale),
    "trunk",
  );
  s.add(
    place(new ConeGeometry(1.4 * scale, 2.6 * scale, 8), ne, 2.6 * scale),
    light ? "leafLight" : "leaf",
  );
  s.add(
    place(new ConeGeometry(1.0 * scale, 2.0 * scale, 8), ne, 3.8 * scale),
    light ? "leafLight" : "leaf",
  );
}

function addHouse(
  s: MergedScenery,
  ne: [number, number],
  size: number,
  roof: "roof" | "roofBlue",
): void {
  const h = size * 0.7;
  s.add(place(new BoxGeometry(size, h, size * 0.8), ne, h / 2), "wall");
  // A pyramid roof: a four-sided cone turned so its edges meet the walls' corners.
  const top = new ConeGeometry(size * 0.78, size * 0.55, 4).rotateY(Math.PI / 4);
  s.add(place(top, ne, h + size * 0.275), roof);
  // A door on the south side.
  const door = new BoxGeometry(size * 0.18, h * 0.45, 0.06);
  const [x, z] = at(...ne);
  s.add(door.translate(x, h * 0.225, z + size * 0.4 + 0.03), "roofBlue", false);
}

function addLighthouse(s: MergedScenery, ne: [number, number]): void {
  s.add(
    place(new SphereGeometry(5, 10, 6, 0, Math.PI * 2, 0, Math.PI / 2).scale(1, 0.45, 1), ne, 0),
    "rock",
  );
  const bands = 5;
  for (let i = 0; i < bands; i++) {
    const r0 = 1.5 - i * 0.12;
    const r1 = 1.5 - (i + 1) * 0.12;
    s.add(
      place(new CylinderGeometry(r1, r0, 2.2, 12), ne, 2.2 + i * 2.2 + 1.1),
      i % 2 === 0 ? "white" : "stripe",
    );
  }
  const top = 2.2 + bands * 2.2;
  s.add(place(new CylinderGeometry(0.8, 0.8, 1.2, 10), ne, top + 0.6), "lamp");
  s.add(place(new ConeGeometry(1.2, 1.4, 10), ne, top + 1.9), "stripe");
}

function addGate(s: MergedScenery, g: Gate): void {
  const [x, z] = at(...g.ne);
  const ring = new TorusGeometry(g.radiusM, 0.16, 8, 28)
    .rotateY(-g.facingRad)
    .translate(x, g.heightM, z);
  s.add(ring, "gate");
  const post = new CylinderGeometry(0.1, 0.14, g.heightM - g.radiusM, 6);
  s.add(post.translate(x, (g.heightM - g.radiusM) / 2, z), "white");
}

function addHills(s: MergedScenery): void {
  const r = random(3);
  for (let i = 0; i < 14; i++) {
    const angle = (i / 14) * 2 * Math.PI + r() * 0.3;
    const distance = 150 + r() * 70;
    const radius = 30 + r() * 30;
    const hill = new SphereGeometry(radius, 12, 6, 0, Math.PI * 2, 0, Math.PI / 2).scale(
      1,
      0.35 + r() * 0.25,
      1,
    );
    s.add(
      place(hill, [Math.cos(angle) * distance, Math.sin(angle) * distance], 0),
      i % 2 ? "grassDark" : "grass",
    );
  }
}

/**
 * The pad and the ground marks: flat shapes a few mm above the grass, no outlines, in three layers
 * that lie on each other (`MergedScenery.build`'s decal layers): the rims and the path, then the
 * pad and the water, then the marks on the pad.
 */
function groundMarks(): [MergedScenery, MergedScenery, MergedScenery] {
  const layers: [MergedScenery, MergedScenery, MergedScenery] = [
    new MergedScenery(),
    new MergedScenery(),
    new MergedScenery(),
  ];
  const [rims, areas, marks] = layers;
  const flat = (radius: number, ne: [number, number], y: number) => {
    const [x, z] = at(...ne);
    return new CircleGeometry(radius, 40).rotateX(-Math.PI / 2).translate(x, y, z);
  };
  rims.add(flat(PAD_RADIUS_M + 0.25, [0, 0], 0.004), "white", false);
  areas.add(flat(PAD_RADIUS_M, [0, 0], 0.008), "pad", false);
  // A ring on the pad and a bar pointing north, so the pad shows which way is which.
  const ring = new RingGeometry(PAD_RADIUS_M * 0.6, PAD_RADIUS_M * 0.7, 40);
  marks.add(ring.rotateX(-Math.PI / 2).translate(0, 0.012, 0), "padMark", false);
  const bar = new PlaneGeometry(0.14, PAD_RADIUS_M * 0.9).rotateX(-Math.PI / 2);
  marks.add(bar.translate(0, 0.012, -PAD_RADIUS_M * 0.45), "padMark", false);
  // A sandy path from the pad to the town, starting outside the pad's rim.
  const [tx, tz] = at(-14, 26);
  const length = Math.hypot(tx, tz);
  const path = new PlaneGeometry(2, length - 4)
    .rotateX(-Math.PI / 2)
    .rotateY(Math.atan2(tx, tz))
    .translate((tx / length) * (length / 2 + 0.5), 0.004, (tz / length) * (length / 2 + 0.5));
  rims.add(path, "sand", false);
  // The pond: water in a sandy rim.
  rims.add(flat(POND.radiusM + 1.2, POND.ne, 0.004), "sand", false);
  areas.add(flat(POND.radiusM, POND.ne, 0.008), "water", false);
  return layers;
}

/** Puffy clouds: flattened blobs in groups, high up and far out. Moved slowly by `World.update`. */
function clouds(): Group {
  const s = new MergedScenery();
  const r = random(11);
  for (let i = 0; i < 10; i++) {
    const angle = r() * 2 * Math.PI;
    const distance = 70 + r() * 140;
    const [cx, cz] = at(Math.cos(angle) * distance, Math.sin(angle) * distance);
    const cy = 35 + r() * 30;
    const puffs = 3 + Math.floor(r() * 4);
    for (let j = 0; j < puffs; j++) {
      const size = 4 + r() * 5;
      const blob = new IcosahedronGeometry(size, 1).scale(1.4, 0.6, 1);
      s.add(
        blob.translate(cx + (j - puffs / 2) * size * 1.1, cy + r() * 2, cz + (r() - 0.5) * 6),
        j % 2 ? "cloud" : "cloudShade",
        false,
      );
    }
  }
  const group = new Group();
  for (const m of s.build()) group.add(m);
  return group;
}

/** A sky dome: the gradient from the horizon colour to the zenith colour, behind everything. */
function sky(): Mesh {
  const material = new ShaderMaterial({
    uniforms: {
      uZenith: { value: new Color(PALETTE.skyZenith) },
      uHorizon: { value: new Color(PALETTE.skyHorizon) },
      uSun: { value: new Color(PALETTE.sun) },
      uGlow: { value: new Color(PALETTE.sunGlow) },
      uSunDir: { value: new Vector3(...sunDirection()) },
      uSunSize: { value: new Vector3(SUN.discRad, SUN.glowRad, SUN.glowStrength) },
    },
    vertexShader: /* glsl */ `
      varying vec3 vDir;
      void main() {
        vDir = normalize(position);
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
      }`,
    fragmentShader: /* glsl */ `
      uniform vec3 uZenith;
      uniform vec3 uHorizon;
      uniform vec3 uSun;
      uniform vec3 uGlow;
      uniform vec3 uSunDir;
      uniform vec3 uSunSize; // disc radius, glow radius (rad), glow strength
      varying vec3 vDir;
      void main() {
        float t = smoothstep(0.0, 0.55, max(vDir.y, 0.0));
        vec3 colour = mix(uHorizon, uZenith, t);
        // The sun: a flat toon disc with a soft glow around it.
        float angle = acos(clamp(dot(normalize(vDir), uSunDir), -1.0, 1.0));
        colour = mix(colour, uGlow, uSunSize.z * (1.0 - smoothstep(uSunSize.x, uSunSize.y, angle)));
        colour = mix(colour, uSun, 1.0 - smoothstep(uSunSize.x * 0.9, uSunSize.x, angle));
        gl_FragColor = vec4(colour, 1.0);
        #include <colorspace_fragment>
      }`,
    side: BackSide,
    depthWrite: false,
  });
  const dome = new Mesh(new SphereGeometry(600, 24, 12), material);
  dome.renderOrder = -1;
  return dome;
}

/** The soft shadow blob under the aircraft: darker and smaller the closer it is to the ground. */
export class ShadowBlob {
  readonly mesh: Mesh;
  private readonly material: MeshBasicMaterial;

  constructor() {
    // A radial gradient as vertex alpha would need a custom shader; a few stacked discs of falling
    // opacity read as a soft edge and stay one material.
    this.material = new MeshBasicMaterial({
      color: PALETTE.shadowBlob,
      transparent: true,
      opacity: 0.35,
      depthWrite: false,
    });
    const g = new CircleGeometry(1, 32).rotateX(-Math.PI / 2);
    this.mesh = new Mesh(g, this.material);
    const rim = new Mesh(
      new CircleGeometry(1.35, 32).rotateX(-Math.PI / 2),
      new MeshBasicMaterial({
        color: PALETTE.shadowBlob,
        transparent: true,
        opacity: 0.12,
        depthWrite: false,
      }),
    );
    rim.position.y = -0.001;
    this.mesh.add(rim);
    this.mesh.renderOrder = 1;
  }

  /** Under the aircraft at render-world (x, z), `heightM` above the ground, `sizeM` its radius. */
  update(x: number, z: number, heightM: number, sizeM: number): void {
    const fade = Math.max(0, 1 - heightM / 25);
    this.mesh.visible = fade > 0;
    this.mesh.position.set(x, 0.015, z);
    const r = sizeM * (0.8 + Math.min(heightM, 25) * 0.04);
    this.mesh.scale.set(r, 1, r);
    this.material.opacity = 0.4 * fade;
    const rim = this.mesh.children[0] as Mesh;
    (rim.material as MeshBasicMaterial).opacity = 0.15 * fade;
  }
}

/** The grass tile as a texture: its pixels drawn into a canvas, repeating, with mipmaps. */
function grassTexture(groundM: number): CanvasTexture {
  const n = GRASS_TEXTURE.sizePx;
  const canvas = document.createElement("canvas");
  canvas.width = n;
  canvas.height = n;
  const ctx = canvas.getContext("2d");
  if (ctx === null) throw new Error("no 2D canvas for the grass texture");
  ctx.putImageData(new ImageData(grassPixels(), n, n), 0, 0);
  const texture = new CanvasTexture(canvas);
  texture.wrapS = RepeatWrapping;
  texture.wrapT = RepeatWrapping;
  texture.repeat.set(grassRepeat(groundM), grassRepeat(groundM));
  texture.colorSpace = SRGBColorSpace;
  texture.generateMipmaps = true;
  texture.minFilter = LinearMipmapLinearFilter;
  texture.anisotropy = GRASS_TEXTURE.anisotropy;
  return texture;
}

const GROUND_SIDE_M = 1200;

/** The whole map: lights, sky, fog, ground and scenery, added to `scene`. */
export class World {
  private readonly clouds: Group;
  private readonly sun: DirectionalLight;
  private readonly blob = new ShadowBlob();
  private readonly scene: Scene;
  private shadowsOn = false;

  constructor(scene: Scene) {
    this.scene = scene;
    scene.background = new Color(PALETTE.skyHorizon);
    scene.fog = new Fog(PALETTE.skyHorizon, FOG.near, FOG.far);
    // Shadows are tinted, never black: the hemisphere light's ground colour fills the dark band.
    scene.add(new HemisphereLight(PALETTE.white, PALETTE.shadowTint, 1.6));
    const sun = new DirectionalLight(PALETTE.white, 2.2);
    sun.position.set(...SUN.direction);
    sun.shadow.mapSize.set(SHADOWS.mapSizePx, SHADOWS.mapSizePx);
    const cam = sun.shadow.camera;
    cam.left = -SHADOWS.halfExtentM;
    cam.right = SHADOWS.halfExtentM;
    cam.top = SHADOWS.halfExtentM;
    cam.bottom = -SHADOWS.halfExtentM;
    cam.near = SHADOWS.nearM;
    cam.far = SHADOWS.farM;
    cam.updateProjectionMatrix();
    sun.shadow.bias = SHADOWS.bias;
    sun.shadow.normalBias = SHADOWS.normalBias;
    this.sun = sun;
    scene.add(sun);
    scene.add(sun.target);
    scene.add(sky());
    scene.add(this.blob.mesh);

    const groundMaterial = toonMaterial("white");
    groundMaterial.map = grassTexture(GROUND_SIDE_M);
    const ground = new Mesh(
      new PlaneGeometry(GROUND_SIDE_M, GROUND_SIDE_M).rotateX(-Math.PI / 2),
      groundMaterial,
    );
    ground.receiveShadow = true;
    scene.add(ground);

    for (const [i, layer] of groundMarks().entries()) {
      for (const m of layer.build(i + 1)) {
        m.receiveShadow = true;
        scene.add(m);
      }
    }
    const s = new MergedScenery();
    for (const g of GATES) addGate(s, g);
    for (const [i, ne] of treePositions().entries()) {
      addTree(s, ne, 0.8 + ((i * 37) % 10) / 20, i % 3 === 0);
    }
    for (const h of TOWN) addHouse(s, h.ne, h.sizeM, h.roof);
    addLighthouse(s, LIGHTHOUSE);
    addHills(s);
    for (const m of s.build()) {
      // The outline hulls (shader material) neither cast nor receive shadows.
      if (m.material instanceof ShaderMaterial) {
        scene.add(m);
        continue;
      }
      m.castShadow = true;
      m.receiveShadow = true;
      scene.add(m);
    }

    this.clouds = clouds();
    scene.add(this.clouds);
  }

  /** Makes every toon mesh under `root` (the aircraft) cast a shadow. */
  addCaster(root: Object3D): void {
    root.traverse((o) => {
      // Only solid toon parts: the outline hulls and the see-through propeller discs (a transparent
      // basic material, whose opacity the shadow pass ignores) cast nothing.
      if (o instanceof Mesh && o.material instanceof MeshToonMaterial) o.castShadow = true;
    });
  }

  /**
   * Sets the quality: "high" turns the sun's shadow map on, "low" shows the blob under the aircraft
   * instead. Materials are recompiled, as the shadow code is part of their shaders.
   */
  setQuality(quality: Quality, renderer: WebGLRenderer): void {
    const flags = qualityFlags(quality);
    this.shadowsOn = flags.shadowMap;
    renderer.shadowMap.enabled = flags.shadowMap;
    renderer.shadowMap.type = PCFSoftShadowMap;
    this.sun.castShadow = flags.shadowMap;
    this.blob.mesh.visible = flags.blobShadow;
    this.scene.traverse((o) => {
      if (!(o instanceof Mesh)) return;
      for (const m of Array.isArray(o.material) ? o.material : [o.material]) m.needsUpdate = true;
    });
  }

  /**
   * Once per frame: the shadow camera follows the aircraft at render-world `pos` (snapped to
   * shadow-map texels), and the blob goes under it, `heightM` above the ground.
   */
  follow(pos: [number, number, number], heightM: number, sizeM: number): void {
    if (this.shadowsOn) {
      const focus = snapToTexels(shadowFocus(pos));
      this.sun.target.position.set(...focus);
      this.sun.position.set(...lightPosition(focus));
      this.sun.target.updateMatrixWorld();
    }
    if (this.blob.mesh.visible) this.blob.update(pos[0], pos[2], heightM, sizeM);
  }

  /** Lets the clouds drift: a slow turn about the pad, one revolution in about an hour. */
  update(dtS: number): void {
    this.clouds.rotation.y += dtS * ((2 * Math.PI) / 3600);
  }
}
