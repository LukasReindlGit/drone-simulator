// The quick bake's solver: XFOIL polars and AVL lift-slope ratios, combined by the strip build-up
// (strips.ts), the post-stall model (poststall.ts) and the body model (body.ts) into the six
// coefficients over α, β and airspeed. See docs/08-aerodynamics-and-mass.md, "Quick bake".
import type { Vec3 } from "@drone-sim/design";
import { type AvlCase, type AvlSurfaceForce, avlBodyForce, runAvl } from "./avl.js";
import { AIR_KINEMATIC_VISCOSITY, bodyForce } from "./body.js";
import { type AeroGeometry, type AeroPanel, panelAreaM2, panelMac } from "./geometry.js";
import { fullRangeSection, type PolarPoint } from "./poststall.js";
import {
  add,
  type ForceMoment,
  interferenceFactor,
  liftSlopeRatio,
  linearSection,
  normalForceRatio,
  type PanelSection,
  panelAspectRatio,
  panelForce,
  panelPolar,
  perpendicular,
  sumForces,
  velocityDirection,
  windForces,
} from "./strips.js";
import { type AeroGrid, type AeroSolver, type AeroTables, COEFFICIENTS } from "./tables.js";
import { isSymmetricAirfoil, runXfoil } from "./xfoil.js";

const DEG = Math.PI / 180;

/** The perturbations AVL flies for the slope ratios: α and β of 2°, each alone. */
export const AVL_CASES: readonly AvlCase[] = [
  { alphaDeg: 2, betaDeg: 0 },
  { alphaDeg: 0, betaDeg: 2 },
];

const range = (from: number, to: number, step: number) =>
  Array.from({ length: Math.round((to - from) / step) + 1 }, (_, i) => from + i * step);

/**
 * The grid the example is baked on: α over the whole circle, 2° steps through attached flow and
 * stall, 10° beyond; β from -90 to 90°; airspeeds from slow transition to fast cruise.
 */
export const QUICK_GRID: AeroGrid = {
  alphaDeg: [...range(-180, -40, 10), ...range(-30, 30, 2), ...range(40, 180, 10)],
  betaDeg: [-90, -60, -45, -30, -20, -10, -5, 0, 5, 10, 20, 30, 45, 60, 90],
  airspeedMps: [5, 10, 15, 20, 25],
};

/** Reynolds numbers are rounded to two significant digits, so panels of equal chord share a polar. */
export function roundReynolds(re: number): number {
  return Number(re.toPrecision(2));
}

export interface QuickSolverPrograms {
  /** Attached-flow polar of an airfoil at a Reynolds number (default: XFOIL). */
  polar: (airfoil: string, reynolds: number) => Promise<PolarPoint[]>;
  /** Per-surface forces for each case (default: AVL). */
  surfaces: (
    geometry: AeroGeometry,
    cases: readonly AvlCase[],
  ) => Promise<Map<string, AvlSurfaceForce>[]>;
}

/** What the solver found on the way, for the log and the docs. */
export interface QuickBakeReport {
  /** Per panel id: AVL's lift-slope ratio k. */
  slopeRatio: Record<string, number>;
  /** Per panel id: AVL's interference ratio f (whole aircraft over its own X alone). */
  interference: Record<string, number>;
  /** Per airspeed and panel id: Reynolds number and the 3D stall angles in degrees. */
  panels: { airspeedMps: number; id: string; reynolds: number; stallDeg: [number, number] }[];
}

/** The quick bake: XFOIL 6.99 and AVL 3.52 in docker/aero, plus the strip build-up. */
export class QuickSolver implements AeroSolver {
  /** Bump the suffix when the method changes, so every cached quick bake is redone. */
  readonly id = "quick:xfoil6.99+avl3.52:strips-2";
  readonly level = "quick";
  report: QuickBakeReport = { slopeRatio: {}, interference: {}, panels: [] };
  private readonly programs: QuickSolverPrograms;

  constructor(programs: Partial<QuickSolverPrograms> = {}) {
    this.programs = {
      polar: programs.polar ?? ((a, re) => runXfoil(a, re)),
      surfaces: programs.surfaces ?? ((g, c) => runAvl(g, c)),
    };
  }

  async solve(geometry: AeroGeometry, grid: AeroGrid, inputHash: string): Promise<AeroTables> {
    const ref = geometry.reference;
    const report: QuickBakeReport = { slopeRatio: {}, interference: {}, panels: [] };
    // The strip model takes each panel's lift towards its normal n = s × x, which points up on one
    // side and down on the other: right for a symmetric section only. A cambered one would need its
    // suction side tracked per panel (and in AVL's camber line), which is not built yet.
    for (const p of geometry.panels) {
      if (!isSymmetricAirfoil(p.airfoil)) {
        throw new Error(`quick bake: ${p.id} has ${p.airfoil}; only symmetric airfoils so far`);
      }
    }

    // 1. From AVL: each component alone (slope ratio k) and the whole aircraft (interference f).
    const forcesOf = (runs: Map<string, AvlSurfaceForce>[], id: string) =>
      AVL_CASES.map((c, i) => {
        const f = runs[i]?.get(id);
        if (f === undefined) throw new Error(`avl returned no forces for ${id}`);
        return avlBodyForce(f, c.alphaDeg);
      });
    const velocities = AVL_CASES.map((c) => velocityDirection(c.alphaDeg * DEG, c.betaDeg * DEG));
    const whole = await this.programs.surfaces(geometry, AVL_CASES);
    const slope = new Map<string, number>();
    const interference = new Map<string, number>();
    for (const component of componentsOf(geometry)) {
      const panels = geometry.panels.filter((p) => p.component === component);
      const { body: _body, ...rest } = geometry;
      const alone = await this.programs.surfaces({ ...rest, panels }, AVL_CASES);
      for (const panel of panels) {
        const own = forcesOf(alone, panel.id);
        const all = forcesOf(whole, panel.id);
        const k = liftSlopeRatio(
          panel,
          ref,
          own.map((avlForce, i) => ({ avlForce, velocity: velocities[i] as Vec3 })),
        );
        const f = normalForceRatio(
          panel,
          all.map((a, i) => ({ a, b: own[i] as Vec3 })),
        );
        slope.set(panel.id, k);
        interference.set(panel.id, f);
        report.slopeRatio[panel.id] = k;
        report.interference[panel.id] = f;
      }
    }

    // 2. Sections per airspeed: XFOIL at the panel's Reynolds number, lifting line, post-stall.
    const polars = new Map<string, Promise<PolarPoint[]>>();
    const polarFor = (airfoil: string, re: number) => {
      const key = `${airfoil}@${re}`;
      let p = polars.get(key);
      if (p === undefined) {
        p = this.programs.polar(airfoil, re);
        polars.set(key, p);
      }
      return p;
    };
    const sections: Map<string, PanelModel>[] = [];
    for (const v of grid.airspeedMps) {
      const byPanel = new Map<string, PanelModel>();
      for (const panel of geometry.panels) {
        const re = roundReynolds((v * panelMac(panel).chordM) / AIR_KINEMATIC_VISCOSITY);
        const k = slope.get(panel.id) as number;
        const polar = panelPolar(await polarFor(panel.airfoil, re), k);
        const first = polar[0] as PolarPoint;
        const last = polar[polar.length - 1] as PolarPoint;
        byPanel.set(panel.id, {
          section: {
            section: fullRangeSection(polar, panelAspectRatio(panel)),
            stallPosRad: last.alphaRad,
            stallNegRad: -first.alphaRad,
          },
          linear: linearSection(k),
          interference: interference.get(panel.id) as number,
        });
        report.panels.push({
          airspeedMps: v,
          id: panel.id,
          reynolds: re,
          stallDeg: [first.alphaRad / DEG, last.alphaRad / DEG],
        });
      }
      sections.push(byPanel);
    }

    // 3. Tables.
    const coefficients = Object.fromEntries(
      COEFFICIENTS.map((c) => [c, [] as number[][][]]),
    ) as AeroTables["coefficients"];
    grid.airspeedMps.forEach((v, iv) => {
      for (const c of COEFFICIENTS) coefficients[c].push([]);
      for (const betaDeg of grid.betaDeg) {
        const rows = Object.fromEntries(COEFFICIENTS.map((c) => [c, [] as number[]]));
        for (const alphaDeg of grid.alphaDeg) {
          const c = aircraftCoefficients(geometry, sections[iv] as Map<string, PanelModel>, {
            alphaRad: alphaDeg * DEG,
            betaRad: betaDeg * DEG,
            airspeedMps: v,
          });
          for (const name of COEFFICIENTS) rows[name]?.push(c[name]);
        }
        for (const name of COEFFICIENTS) coefficients[name][iv]?.push(rows[name] as number[]);
      }
    });

    this.report = report;
    return {
      format: "drone-sim/aero-tables",
      version: 1,
      level: this.level,
      solver: this.id,
      inputHash,
      reference: ref,
      grid,
      coefficients,
    };
  }
}

/** A panel's aerodynamics at one airspeed. */
export interface PanelModel {
  /** Full-range section with the panel's lifting line (poststall.ts, `panelPolar`). */
  section: PanelSection;
  /** Its linear counterpart, c_l = k·2π·α: what the panel's lift would be without stall. */
  linear: PanelSection;
  /** AVL's interference ratio f, see `interferenceFactor`. */
  interference: number;
}

/** The components of the geometry in order of first appearance. */
export function componentsOf(geometry: AeroGeometry): string[] {
  return [...new Set(geometry.panels.map((p) => p.component))];
}

/** Area-weighted x of the panels' MAC leading edges per component: which X is ahead. */
function componentX(geometry: AeroGeometry): Map<string, number> {
  const out = new Map<string, number>();
  for (const c of componentsOf(geometry)) {
    const panels = geometry.panels.filter((p) => p.component === c);
    let xs = 0;
    let area = 0;
    for (const p of panels) {
      xs += panelMac(p).leadingEdge[0] * panelAreaM2(p);
      area += panelAreaM2(p);
    }
    out.set(c, xs / area);
  }
  return out;
}

/**
 * The six coefficients of the whole aircraft at one flow condition: panels plus body. First every
 * panel without interference, to get each component's lift against its linear value (g, see
 * `interferenceFactor`); then every panel with the downwash of the components upstream of it.
 */
export function aircraftCoefficients(
  geometry: AeroGeometry,
  models: ReadonlyMap<string, PanelModel>,
  at: { alphaRad: number; betaRad: number; airspeedMps: number },
): Record<(typeof COEFFICIENTS)[number], number> {
  const ref = geometry.reference;
  const velocity = velocityDirection(at.alphaRad, at.betaRad);
  const modelOf = (p: AeroPanel) => {
    const m = models.get(p.id);
    if (m === undefined) throw new Error(`no section for ${p.id}`);
    return m;
  };
  const lift = new Map<string, { actual: Vec3; linear: Vec3 }>();
  for (const p of geometry.panels) {
    const m = modelOf(p);
    const prev = lift.get(p.component) ?? { actual: [0, 0, 0], linear: [0, 0, 0] };
    const actual = perpendicular(panelForce(p, m.section, velocity, ref).force, velocity);
    const linear = perpendicular(panelForce(p, m.linear, velocity, ref).force, velocity);
    lift.set(p.component, { actual: add(prev.actual, actual), linear: add(prev.linear, linear) });
  }
  const xOf = componentX(geometry);
  const parts: ForceMoment[] = geometry.panels.map((p: AeroPanel) => {
    const m = modelOf(p);
    const x = xOf.get(p.component) as number;
    let actual: Vec3 = [0, 0, 0];
    let linear: Vec3 = [0, 0, 0];
    for (const [c, l] of lift) {
      // Upstream: further along the direction of flight.
      if (c === p.component || ((xOf.get(c) as number) - x) * velocity[0] <= 0) continue;
      actual = add(actual, l.actual);
      linear = add(linear, l.linear);
    }
    const lin = Math.hypot(...linear);
    const g = lin > 1e-12 ? Math.hypot(...actual) / lin : 0;
    const factor = lin > 1e-12 ? interferenceFactor(m.interference, g) : 1;
    return panelForce(p, m.section, velocity, ref, factor);
  });
  if (geometry.body) parts.push(bodyForce(geometry.body, ref, velocity, at.airspeedMps));
  const total = sumForces(parts);
  const { CL, CD, CY } = windForces(total.force, at.alphaRad, at.betaRad);
  return {
    CL,
    CD,
    CY,
    Cl: total.moment[0] / ref.spanM,
    Cm: total.moment[1] / ref.chordM,
    Cn: total.moment[2] / ref.spanM,
  };
}
