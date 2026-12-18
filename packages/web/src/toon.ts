// Toon shading and outlines (docs/09-art-direction.md, "Technical guardrails"): Three.js's
// `MeshToonMaterial` with a small gradient map of `TOON_BANDS`, and an inverted-hull outline drawn
// in screen pixels. Static scenery is merged into one mesh per material (vertex colours), so the
// whole map costs a handful of draw calls.
import {
  BackSide,
  type BufferGeometry,
  Color,
  DataTexture,
  Float32BufferAttribute,
  Mesh,
  MeshToonMaterial,
  NearestFilter,
  type Object3D,
  RedFormat,
  ShaderMaterial,
  UniformsLib,
  UniformsUtils,
  Vector2,
} from "three";
import { mergeGeometries, mergeVertices } from "three/addons/utils/BufferGeometryUtils.js";
import { type ColorName, OUTLINE_PX, PALETTE, TOON_BANDS } from "./theme.js";

let gradient: DataTexture | undefined;

/** The toon gradient map: one texel per band, nearest filtering, so the light steps. */
export function toonGradient(): DataTexture {
  if (gradient === undefined) {
    const data = Uint8Array.from(TOON_BANDS.map((b) => Math.round(b * 255)));
    gradient = new DataTexture(data, data.length, 1, RedFormat);
    gradient.minFilter = NearestFilter;
    gradient.magFilter = NearestFilter;
    gradient.generateMipmaps = false;
    gradient.needsUpdate = true;
  }
  return gradient;
}

/** A toon material of one palette colour, or one that takes its colours from the vertices. */
export function toonMaterial(color: ColorName | "vertex"): MeshToonMaterial {
  return color === "vertex"
    ? new MeshToonMaterial({ gradientMap: toonGradient(), vertexColors: true })
    : new MeshToonMaterial({ gradientMap: toonGradient(), color: PALETTE[color] });
}

/** Every outline material, so the page can tell them the canvas size. */
const outlineMaterials = new Set<ShaderMaterial>();
/** The drawing buffer's size and pixel ratio; outlines made later start with it. */
const screen = { width: 1, height: 1, pixelRatio: 1 };

function applyResolution(m: ShaderMaterial): void {
  (m.uniforms.uResolution?.value as Vector2).set(screen.width, screen.height);
  if (m.uniforms.uWidth !== undefined) m.uniforms.uWidth.value = OUTLINE_PX * screen.pixelRatio;
}

/** Tells the outlines the drawing buffer's size in pixels, so their width is in pixels. */
export function setOutlineResolution(width: number, height: number, pixelRatio: number): void {
  screen.width = width;
  screen.height = height;
  screen.pixelRatio = pixelRatio;
  for (const m of outlineMaterials) applyResolution(m);
}

/**
 * The outline: the back faces of the mesh, pushed out along their normals by a fixed number of
 * pixels on screen, in the outline colour. Fogged like the rest, so far landmarks fade out.
 */
export function outlineMaterial(): ShaderMaterial {
  const m = new ShaderMaterial({
    uniforms: UniformsUtils.merge([
      UniformsLib.fog,
      {
        uColor: { value: new Color(PALETTE.outline) },
        uWidth: { value: OUTLINE_PX },
        uResolution: { value: new Vector2(1, 1) },
      },
    ]),
    vertexShader: /* glsl */ `
      #include <common>
      #include <fog_pars_vertex>
      uniform float uWidth;
      uniform vec2 uResolution;
      void main() {
        vec4 mvPosition = modelViewMatrix * vec4(position, 1.0);
        vec4 clip = projectionMatrix * mvPosition;
        vec2 dir = (projectionMatrix * vec4(normalize(normalMatrix * normal), 0.0)).xy;
        float len = length(dir);
        if (len > 1e-6) clip.xy += dir / len * uWidth * 2.0 / uResolution * clip.w;
        gl_Position = clip;
        #include <fog_vertex>
      }`,
    fragmentShader: /* glsl */ `
      #include <common>
      #include <fog_pars_fragment>
      uniform vec3 uColor;
      void main() {
        gl_FragColor = vec4(uColor, 1.0);
        #include <tonemapping_fragment>
        #include <colorspace_fragment>
        #include <fog_fragment>
      }`,
    side: BackSide,
    fog: true,
  });
  outlineMaterials.add(m);
  applyResolution(m);
  return m;
}

/**
 * The geometry for an outline: positions only, with coincident vertices merged and smooth normals,
 * so the hull has no cracks at hard edges.
 */
export function outlineGeometry(g: BufferGeometry): BufferGeometry {
  const positions = g.clone();
  for (const name of Object.keys(positions.attributes)) {
    if (name !== "position") positions.deleteAttribute(name);
  }
  const merged = mergeVertices(positions, 1e-4);
  merged.computeVertexNormals();
  return merged;
}

/**
 * Frees the GPU side of `root` and everything under it (geometries, materials; the shared gradient
 * texture stays), and forgets its outline materials. For meshes that are thrown away and not reused.
 */
export function disposeTree(root: Object3D): void {
  root.traverse((o) => {
    if (!(o instanceof Mesh)) return;
    o.geometry.dispose();
    for (const m of Array.isArray(o.material) ? o.material : [o.material]) {
      if (m instanceof ShaderMaterial) outlineMaterials.delete(m);
      m.dispose();
    }
  });
}

/** How many outline materials are alive (tests). */
export function outlineMaterialCount(): number {
  return outlineMaterials.size;
}

/** A mesh with its outline as a child. */
export function outlined(g: BufferGeometry, color: ColorName): Mesh {
  const mesh = new Mesh(g, toonMaterial(color));
  mesh.add(new Mesh(outlineGeometry(g), outlineMaterial()));
  return mesh;
}

/** Paints a whole geometry in one palette colour (a `color` attribute), for merging. */
export function painted(g: BufferGeometry, color: ColorName): BufferGeometry {
  const c = new Color(PALETTE[color]);
  const n = g.getAttribute("position").count;
  const colors = new Float32Array(n * 3);
  for (let i = 0; i < n; i++) colors.set([c.r, c.g, c.b], i * 3);
  g.setAttribute("color", new Float32BufferAttribute(colors, 3));
  return g;
}

/**
 * Collects coloured parts and merges them: one toon mesh, plus one outline mesh for the parts that
 * have outlines.
 */
export class MergedScenery {
  private readonly parts: BufferGeometry[] = [];
  private readonly outlines: BufferGeometry[] = [];

  /** Adds a part (already moved into place) in a colour; `outline` false for flat ground marks. */
  add(g: BufferGeometry, color: ColorName, outline = true): void {
    const flat = g.index === null ? g : g.toNonIndexed();
    for (const name of Object.keys(flat.attributes)) {
      if (name !== "position" && name !== "normal") flat.deleteAttribute(name);
    }
    this.parts.push(painted(flat, color));
    if (outline) this.outlines.push(outlineGeometry(g).toNonIndexed());
  }

  /**
   * The merged meshes; empty parts are left out. `decalLayer` > 0: flat marks lying on another
   * surface, drawn with a polygon offset that grows with the layer, so a mark wins against the
   * ground and a mark on a mark against both, without flickering (z-fighting).
   */
  build(decalLayer = 0): Mesh[] {
    const meshes: Mesh[] = [];
    const all = this.parts.length === 0 ? null : mergeGeometries(this.parts);
    if (all !== null) {
      const material = toonMaterial("vertex");
      if (decalLayer > 0) {
        material.polygonOffset = true;
        material.polygonOffsetFactor = -decalLayer;
        material.polygonOffsetUnits = -4 * decalLayer;
      }
      meshes.push(new Mesh(all, material));
    }
    const hull = this.outlines.length === 0 ? null : mergeGeometries(this.outlines);
    if (hull !== null) meshes.push(new Mesh(hull, outlineMaterial()));
    return meshes;
  }
}
