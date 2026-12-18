// Coefficient plots as SVG text: one small chart per coefficient over α, one line per series. Pure,
// no I/O. Used by the bake command (cli.ts) for the docs and issue comments.
import { type AeroTables, COEFFICIENTS } from "./tables.js";

const COLOURS = ["#1f6feb", "#d1242f", "#1a7f37", "#9a6700", "#8250df", "#57606a"];

export interface Series {
  label: string;
  /** Index into the grid's airspeeds and sideslips. */
  airspeed: number;
  beta: number;
}

const esc = (s: string) => s.replace(/&/g, "&amp;").replace(/</g, "&lt;");
const num = (x: number) => (Math.abs(x) < 1e-9 ? "0" : Number(x.toPrecision(3)).toString());

/** Six charts (CL, CD, CY / Cl, Cm, Cn) over α, one line per series. */
export function coefficientPlot(t: AeroTables, title: string, series: readonly Series[]): string {
  const w = 1200;
  const h = 760;
  const cols = 3;
  const cw = 360;
  const ch = 280;
  const left = 60;
  const top = 70;
  const gapX = 30;
  const gapY = 70;
  const alpha = t.grid.alphaDeg;
  const aMin = Math.min(...alpha);
  const aMax = Math.max(...alpha);
  const out: string[] = [
    `<svg xmlns="http://www.w3.org/2000/svg" width="${w}" height="${h}" font-family="sans-serif" font-size="12">`,
    `<rect width="${w}" height="${h}" fill="#ffffff"/>`,
    `<text x="${left}" y="28" font-size="16">${esc(title)}</text>`,
  ];
  series.forEach((s, i) => {
    const x = left + i * 190;
    out.push(
      `<line x1="${x}" y1="46" x2="${x + 24}" y2="46" stroke="${COLOURS[i % COLOURS.length]}" stroke-width="2"/>`,
      `<text x="${x + 30}" y="50">${esc(s.label)}</text>`,
    );
  });
  COEFFICIENTS.forEach((name, k) => {
    const ox = left + (k % cols) * (cw + gapX);
    const oy = top + Math.floor(k / cols) * (ch + gapY);
    const lines = series.map((s) => t.coefficients[name][s.airspeed]?.[s.beta] ?? []);
    const all = lines.flat();
    let lo = Math.min(0, ...all);
    let hi = Math.max(0, ...all);
    if (hi - lo < 1e-6) {
      lo -= 0.1;
      hi += 0.1;
    }
    const px = (a: number) => ox + ((a - aMin) / (aMax - aMin)) * cw;
    const py = (v: number) => oy + ch - ((v - lo) / (hi - lo)) * ch;
    out.push(
      `<rect x="${ox}" y="${oy}" width="${cw}" height="${ch}" fill="none" stroke="#8c959f"/>`,
      `<text x="${ox + 6}" y="${oy + 16}" font-size="14">${name}</text>`,
      `<line x1="${ox}" y1="${py(0)}" x2="${ox + cw}" y2="${py(0)}" stroke="#d0d7de"/>`,
      `<text x="${ox - 4}" y="${oy + 4}" text-anchor="end">${num(hi)}</text>`,
      `<text x="${ox - 4}" y="${oy + ch + 4}" text-anchor="end">${num(lo)}</text>`,
    );
    for (const a of [-180, -90, 0, 90, 180]) {
      if (a < aMin || a > aMax) continue;
      out.push(
        `<line x1="${px(a)}" y1="${oy}" x2="${px(a)}" y2="${oy + ch}" stroke="#eaeef2"/>`,
        `<text x="${px(a)}" y="${oy + ch + 16}" text-anchor="middle">${a}°</text>`,
      );
    }
    lines.forEach((row, i) => {
      const pts = row.map((v, j) => `${px(alpha[j] as number).toFixed(1)},${py(v).toFixed(1)}`);
      out.push(
        `<polyline fill="none" stroke="${COLOURS[i % COLOURS.length]}" stroke-width="1.5" points="${pts.join(" ")}"/>`,
      );
    });
    out.push(`<text x="${ox + cw / 2}" y="${oy + ch + 32}" text-anchor="middle">α</text>`);
  });
  out.push("</svg>");
  return `${out.join("\n")}\n`;
}
