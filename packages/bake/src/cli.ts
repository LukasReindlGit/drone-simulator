// The quick aero bake of one aircraft directory, run by scripts/aero-bake.sh inside docker/aero:
//   node packages/bake/dist/cli.js <aircraft dir> [--plots <dir>]
// Writes the tables to <aircraft dir>/baked/aero-<hash>.json (or reads them back if that input hash
// was baked before) and, with --plots, two SVG charts of the coefficients.
import { mkdir, readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadAircraft } from "@drone-sim/design";
import { bakeAero } from "./cache.js";
import { aeroGeometry } from "./geometry.js";
import { coefficientPlot } from "./plot.js";
import { QUICK_GRID, QuickSolver } from "./quick.js";

async function main(args: string[]): Promise<void> {
  const plotsAt = args.indexOf("--plots");
  const plots = plotsAt >= 0 ? args[plotsAt + 1] : undefined;
  const dir = args.find((a, i) => !a.startsWith("--") && (plotsAt < 0 || i !== plotsAt + 1));
  if (dir === undefined || (plotsAt >= 0 && plots === undefined)) {
    throw new Error("usage: cli.js <aircraft dir> [--plots <dir>]");
  }
  const aircraft = loadAircraft(await readFile(join(dir, "aircraft.yaml"), "utf8"));
  const geometry = aeroGeometry(aircraft.skeleton);
  const solver = new QuickSolver();
  const started = Date.now();
  const { tables, path, cached } = await bakeAero(dir, geometry, QUICK_GRID, solver);
  const seconds = ((Date.now() - started) / 1000).toFixed(1);
  console.log(`${cached ? "cached" : `baked in ${seconds} s`}: ${path}`);
  if (!cached) {
    console.log("From AVL per panel: lift-slope ratio k (own X alone), interference ratio f:");
    for (const [id, k] of Object.entries(solver.report.slopeRatio)) {
      const f = solver.report.interference[id] ?? Number.NaN;
      console.log(`  ${id}: k ${k.toFixed(3)}, f ${f.toFixed(3)}`);
    }
    console.log("Reynolds number and 3D stall angles (deg) per airspeed and panel:");
    for (const p of solver.report.panels) {
      const [neg, pos] = p.stallDeg;
      console.log(
        `  ${p.airspeedMps} m/s ${p.id}: Re ${p.reynolds.toExponential(1)}, stall ${neg.toFixed(1)} / ${pos.toFixed(1)}`,
      );
    }
  }
  if (plots !== undefined) {
    await mkdir(plots, { recursive: true });
    const g = tables.grid;
    const beta0 = g.betaDeg.indexOf(0);
    const vMid = Math.floor(g.airspeedMps.length / 2);
    const name = aircraft.aircraft.name;
    const bySpeed = g.airspeedMps.map((v, i) => ({ label: `${v} m/s`, airspeed: i, beta: beta0 }));
    const byBeta = [0, 10, 30]
      .map((b) => g.betaDeg.indexOf(b))
      .filter((i) => i >= 0)
      .map((i) => ({ label: `β ${g.betaDeg[i]}°`, airspeed: vMid, beta: i }));
    const files = {
      [`${name}-aero-alpha.svg`]: coefficientPlot(
        tables,
        `${name}, quick bake: coefficients over α at β = 0`,
        bySpeed,
      ),
      [`${name}-aero-beta.svg`]: coefficientPlot(
        tables,
        `${name}, quick bake: coefficients over α at ${g.airspeedMps[vMid]} m/s by sideslip`,
        byBeta,
      ),
    };
    for (const [file, svg] of Object.entries(files)) {
      await writeFile(join(plots, file), svg);
      console.log(`plot: ${join(plots, file)}`);
    }
  }
}

main(process.argv.slice(2)).catch((e: unknown) => {
  console.error(e instanceof Error ? e.message : e);
  process.exit(1);
});
