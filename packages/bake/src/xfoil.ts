// XFOIL adapter (Mark Drela, MIT, version 6.99; docker/aero): the input script, the polar parser and
// the choice of the attached-flow part of the polar. The script and parser are pure; `runXfoil`
// starts the program.
import type { PolarPoint } from "./poststall.js";
import { runProgram } from "./process.js";

/** Sweep in degrees: 0 up to +20 and, from a fresh boundary layer, 0 down to -20. */
const SWEEP_DEG = 20;
const STEP_DEG = 0.5;

/** XFOIL's own NACA 4-digit generator, e.g. `NACA 0012` → `0012`. Other airfoils are not supported yet. */
export function nacaDigits(airfoil: string): string {
  const m = /^NACA ?(\d{4})$/.exec(airfoil.trim());
  if (!m?.[1])
    throw new Error(`xfoil: only NACA 4-digit airfoils are supported so far: ${airfoil}`);
  return m[1];
}

/**
 * The commands XFOIL reads from stdin: graphics off, the airfoil from XFOIL's NACA generator,
 * repanelled; viscous at the Reynolds number (Mach 0); polar accumulation without a save file
 * (XFOIL 6.99 built with current gfortran fails when it appends to a polar file, so the polar is
 * written once at the end with PWRT).
 */
export function xfoilScript(airfoil: string, reynolds: number, polarFile: string): string {
  return [
    "PLOP",
    "G F",
    "",
    `NACA ${nacaDigits(airfoil)}`,
    "PANE",
    "OPER",
    `VISC ${reynolds.toExponential(4)}`,
    "ITER 200",
    "PACC",
    "",
    "",
    `ASEQ 0 ${SWEEP_DEG} ${STEP_DEG}`,
    "INIT",
    `ASEQ 0 ${-SWEEP_DEG} ${-STEP_DEG}`,
    "PWRT",
    polarFile,
    "",
    "QUIT",
    "",
  ].join("\n");
}

/**
 * The points of an XFOIL polar file (columns alpha, CL, CD, ...), angles in radians, sorted by angle,
 * one point per angle (XFOIL lists α = 0 once per sweep).
 */
export function parseXfoilPolar(text: string): PolarPoint[] {
  const byAngle = new Map<number, PolarPoint>();
  let inTable = false;
  for (const line of text.split("\n")) {
    if (/^\s*-{6}/.test(line)) {
      inTable = true;
      continue;
    }
    if (!inTable) continue;
    const cols = line.trim().split(/\s+/).map(Number);
    const [alphaDeg, cl, cd] = cols;
    if (cols.length < 3 || alphaDeg === undefined || cl === undefined || cd === undefined) continue;
    if (![alphaDeg, cl, cd].every(Number.isFinite)) continue;
    byAngle.set(alphaDeg, { alphaRad: (alphaDeg * Math.PI) / 180, cl, cd });
  }
  if (!inTable) throw new Error("xfoil: no polar table in the output");
  return [...byAngle.values()].sort((a, b) => a.alphaRad - b.alphaRad);
}

/**
 * The stall on one side of a sweep that starts at α = 0, given in the order it was swept: the first
 * point whose |C_L| is larger than that of both following points, and at least half the largest
 * |C_L| of the sweep. The second condition skips the small wiggles of a laminar separation bubble
 * near α = 0 at low Reynolds numbers. A named heuristic: XFOIL's results past the first maximum
 * are not trusted (docs/08, "Quick bake"). Returns the index into `sweep`.
 */
export function stallIndex(sweep: readonly PolarPoint[]): number {
  const mag = sweep.map((p) => Math.abs(p.cl));
  const largest = Math.max(...mag);
  for (let i = 1; i + 2 < sweep.length; i++) {
    const m = mag[i] as number;
    if (m > (mag[i + 1] as number) && m > (mag[i + 2] as number) && m >= 0.5 * largest) return i;
  }
  throw new Error("xfoil: no stall found in the sweep (did it converge?)");
}

/** The attached-flow part of a polar: from the negative stall to the positive stall. */
export function attachedPolar(points: readonly PolarPoint[]): PolarPoint[] {
  const up = points.filter((p) => p.alphaRad >= 0);
  const down = points.filter((p) => p.alphaRad <= 0).reverse();
  if (up[0]?.alphaRad !== 0) throw new Error("xfoil: the polar has no point at α = 0");
  const top = stallIndex(up);
  const bottom = stallIndex(down);
  return [...down.slice(1, bottom + 1).reverse(), ...up.slice(0, top + 1)];
}

/** NACA 00xx: no camber, so the section's c_l is odd and c_d even in α. */
export function isSymmetricAirfoil(airfoil: string): boolean {
  return nacaDigits(airfoil).startsWith("00");
}

/**
 * A symmetric section's polar from its positive half: c_l(-α) = -c_l(α), c_d(-α) = c_d(α), exact
 * for an uncambered section. XFOIL's two sweeps do not converge at the same angles (a point missing
 * on one side changes the interpolation there), and that would make a symmetric aircraft slightly
 * asymmetric.
 */
export function mirrorPositiveHalf(points: readonly PolarPoint[]): PolarPoint[] {
  const up = points.filter((p) => p.alphaRad >= 0);
  const down = up
    .filter((p) => p.alphaRad > 0)
    .map((p) => ({ alphaRad: -p.alphaRad, cl: -p.cl, cd: p.cd }))
    .reverse();
  return [...down, ...up.map((p) => (p.alphaRad === 0 ? { ...p, cl: 0 } : p))];
}

/** Runs XFOIL for one airfoil at one Reynolds number and returns its attached-flow polar. */
export async function runXfoil(
  airfoil: string,
  reynolds: number,
  program = process.env.DRONE_SIM_XFOIL ?? "xfoil",
): Promise<PolarPoint[]> {
  const run = await runProgram(program, xfoilScript(airfoil, reynolds, "polar.txt"), {}, [
    "polar.txt",
  ]);
  const text = run.files.get("polar.txt");
  if (text === undefined) throw new Error(`xfoil wrote no polar:\n${run.stdout.slice(-2000)}`);
  const points = parseXfoilPolar(text);
  return attachedPolar(isSymmetricAirfoil(airfoil) ? mirrorPositiveHalf(points) : points);
}
