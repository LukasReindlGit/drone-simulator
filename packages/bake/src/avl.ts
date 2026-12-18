// AVL adapter (Mark Drela and Harold Youngren, MIT, version 3.52; docker/aero): the geometry file,
// the run script and the parser of AVL's per-surface forces. All pure except `runAvl`.
//
// Axes: AVL's geometry input is X aft, Y right, Z up; its force output is in its "standard axis
// orientation", X forward, Z down, which is body FRD. Per-surface CL and CD are in stability axes
// (rotated from body axes by α only, not by β) and CY is the body-axis side force: checked against
// AVL 3.52's own output for a lone vertical fin in sideslip, whose CD came out as -CX (see the
// fixtures avl-fin.avl and avl-fin-sideslip.txt, and avl.test.ts).
import type { Vec3 } from "@drone-sim/design";
import type { AeroGeometry, AeroPanel } from "./geometry.js";
import { runProgram } from "./process.js";
import { nacaDigits } from "./xfoil.js";

/** Vortex lattice per panel: chordwise and spanwise vortices, cosine spacing both ways. */
const N_CHORD = 8;
const N_SPAN = 12;
/** Spanwise vortices of a carry-through surface. */
const N_CARRY = 4;

const fmt = (x: number) => x.toFixed(6);
/** Body FRD to AVL's geometry axes (X aft, Y right, Z up). */
const toAvl = (p: Vec3): Vec3 => [-p[0], p[1], -p[2]];

/** Name of the carry-through surface of a panel in the AVL model. */
export const carryThroughName = (panelId: string) => `${panelId}_carry`;

/**
 * Where a panel's leading edge and chord would be on the body axis, continuing its straight leading
 * edge and linear chord inwards from the root, with the radius going linearly to 0 (exact for the
 * templates' panels, which point straight away from the axis). Undefined if the root is already on
 * the axis, or if the tip is not further out than the root (nothing to continue inwards).
 */
export function carryThroughRoot(p: AeroPanel): { leadingEdge: Vec3; chordM: number } | undefined {
  const r0 = Math.hypot(p.rootLeadingEdge[1], p.rootLeadingEdge[2]);
  const r1 = Math.hypot(p.tipLeadingEdge[1], p.tipLeadingEdge[2]);
  if (r0 < 1e-9 || r1 - r0 < 1e-9) return undefined;
  const t = -r0 / (r1 - r0);
  const at = (a: number, b: number) => a + (b - a) * t;
  return {
    leadingEdge: [at(p.rootLeadingEdge[0], p.tipLeadingEdge[0]), 0, 0],
    chordM: at(p.rootChordM, p.tipChordM),
  };
}

/**
 * AVL's geometry file: each panel is a surface of its own (no Y-duplication, so any angle around the
 * body works), named by its id, flat (no twist), with the camber line of its NACA airfoil. Panels of
 * the same component share an AVL component index. Mach 0.
 *
 * The body itself is not in the model. Instead, every panel whose root is off the axis is carried
 * through to the axis by one more surface (`<id>_carry`) along its own leading edge and chord line,
 * so the roots are not free edges that shed lift as tips do: the usual vortex-lattice treatment of a
 * wing on a fuselage, the way the trapezoidal reference wing is drawn through the fuselage to the
 * centreline (Raymer, Aircraft Design, 6th ed., chapter 7). A named approximation. Only the exposed panels' forces are used.
 */
export function avlGeometryFile(geometry: AeroGeometry): string {
  const ref = geometry.reference;
  const components = [...new Set(geometry.panels.map((p) => p.component))];
  const r = toAvl(ref.pointBody);
  const lines = [
    "drone-sim quick bake",
    "0.0",
    "0 0 0.0",
    `${fmt(ref.areaM2)} ${fmt(ref.chordM)} ${fmt(ref.spanM)}`,
    `${fmt(r[0])} ${fmt(r[1])} ${fmt(r[2])}`,
  ];
  for (const p of geometry.panels) {
    const naca = nacaDigits(p.airfoil);
    const section = (le: Vec3, chord: number) => {
      const a = toAvl(le);
      return ["SECTION", `${fmt(a[0])} ${fmt(a[1])} ${fmt(a[2])} ${fmt(chord)} 0.0`, "NACA", naca];
    };
    const component = ["COMPONENT", String(components.indexOf(p.component) + 1)];
    lines.push(
      "SURFACE",
      p.id,
      `${N_CHORD} 1.0 ${N_SPAN} 1.0`,
      ...component,
      ...section(p.rootLeadingEdge, p.rootChordM),
      ...section(p.tipLeadingEdge, p.tipChordM),
    );
    const carry = carryThroughRoot(p);
    if (carry) {
      lines.push(
        "SURFACE",
        carryThroughName(p.id),
        `${N_CHORD} 1.0 ${N_CARRY} 1.0`,
        ...component,
        ...section(carry.leadingEdge, carry.chordM),
        ...section(p.rootLeadingEdge, p.rootChordM),
      );
    }
  }
  return `${lines.join("\n")}\n`;
}

/** One AVL run case: angle of attack and sideslip in degrees, no rotation. */
export interface AvlCase {
  alphaDeg: number;
  betaDeg: number;
}

/** The commands for AVL's stdin: load the geometry, then per case set α and β, run, write FN. */
export function avlScript(geometryFile: string, cases: readonly AvlCase[]): string {
  const lines = [`LOAD ${geometryFile}`, "OPER"];
  cases.forEach((c, i) => {
    lines.push(`A A ${c.alphaDeg}`, `B B ${c.betaDeg}`, "X", "FN", `fn${i}.txt`);
  });
  lines.push("", "QUIT", "");
  return lines.join("\n");
}

/** A surface's force coefficients from AVL's FN output, on AVL's Sref. */
export interface AvlSurfaceForce {
  CL: number;
  CD: number;
  CY: number;
}

/** Parses the first table of AVL's FN output ("Surface Forces referred to Sref"): name → forces. */
export function parseAvlSurfaceForces(text: string): Map<string, AvlSurfaceForce> {
  const lines = text.split("\n");
  const head = lines.findIndex((l) => /^\s*n\s+Area\s+CL\s+CD\s+Cm\s+CY\s+Cn\s+Cl/.test(l));
  if (head < 0) throw new Error("avl: no surface force table in the FN output");
  const out = new Map<string, AvlSurfaceForce>();
  for (const line of lines.slice(head + 1)) {
    const cols = line.trim().split(/\s+/);
    if (cols.length < 11) break;
    const [, , cl, cd, , cy] = cols.map(Number);
    const name = cols[10] as string;
    if (cl === undefined || cd === undefined || cy === undefined) break;
    if (![cl, cd, cy].every(Number.isFinite)) {
      throw new Error(`avl: surface ${name} has a force that is not finite`);
    }
    out.set(name, { CL: cl, CD: cd, CY: cy });
  }
  if (out.size === 0) throw new Error("avl: the surface force table is empty");
  return out;
}

/**
 * A surface's force as a body-FRD vector of coefficients: from stability axes (CL, CD) and the body
 * side force CY, X_b = -CD·cos α + CL·sin α, Y_b = CY, Z_b = -CD·sin α - CL·cos α (the stability
 * axes are the body axes turned by α about y; Stevens and Lewis, Aircraft Control and Simulation,
 * 3rd ed., section 2.3).
 */
export function avlBodyForce(f: AvlSurfaceForce, alphaDeg: number): Vec3 {
  const a = (alphaDeg * Math.PI) / 180;
  const c = Math.cos(a);
  const s = Math.sin(a);
  return [-f.CD * c + f.CL * s, f.CY, -f.CD * s - f.CL * c];
}

/** Runs AVL on the geometry for each case and returns each case's per-surface forces. */
export async function runAvl(
  geometry: AeroGeometry,
  cases: readonly AvlCase[],
  program = process.env.DRONE_SIM_AVL ?? "avl",
): Promise<Map<string, AvlSurfaceForce>[]> {
  const outputs = cases.map((_, i) => `fn${i}.txt`);
  const run = await runProgram(
    program,
    avlScript("aircraft.avl", cases),
    { "aircraft.avl": avlGeometryFile(geometry) },
    outputs,
  );
  return outputs.map((name) => {
    const text = run.files.get(name);
    if (text === undefined) throw new Error(`avl wrote no ${name}:\n${run.stdout.slice(-2000)}`);
    return parseAvlSurfaceForces(text);
  });
}
