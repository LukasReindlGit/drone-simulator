// The graphics switch (#41) in a headless Chromium: high on desktop and low on a phone by default,
// the switch changes it and the choice is remembered, and the frame rate of both settings is
// measured and printed. The rate is software rendering (SwiftShader, no GPU) on whatever machine
// runs the test: it compares high with low and says nothing about a real phone. Runs only where a
// Chromium exists and the web app is built (scripts/web-e2e.sh). Set DRONE_SIM_GRAPHICS_SCREENSHOT=
// <dir> to keep screenshots (desktop standing on the pad, desktop low, phone landscape).
import { fileURLToPath } from "node:url";
import { COPTER_TAILSITTER } from "@drone-sim/firmware-ardupilot";
import { chromium, type Page } from "playwright-core";
import { afterEach, describe, expect, test } from "vitest";
import {
  compileExampleAircraft,
  loadExampleAircraft,
  tailsitterSpawn,
} from "./example-aircraft.js";
import { describeAircraft, Gateway } from "./gateway.js";
import { MemoryLogSink } from "./recorder.js";
import { Session } from "./session.js";
import { FakeLauncher, waitForPage } from "./test-helpers.js";

const chromiumPath = process.env.DRONE_SIM_CHROMIUM;
const shotDir = process.env.DRONE_SIM_GRAPHICS_SCREENSHOT;
const SITE = fileURLToPath(new URL("../../web/site", import.meta.url));

const cleanups: (() => Promise<void> | void)[] = [];
afterEach(async () => {
  for (const c of cleanups.splice(0).reverse()) await c();
});

/** Frames rendered per second over `ms` of wall-clock time. */
async function fps(page: Page, ms: number): Promise<number> {
  const frames = () => page.evaluate("window.__droneSim.framesRendered") as Promise<number>;
  const f0 = await frames();
  const t0 = Date.now();
  await new Promise((r) => setTimeout(r, ms));
  const f1 = await frames();
  return ((f1 - f0) * 1000) / (Date.now() - t0);
}

describe.skipIf(chromiumPath === undefined)("graphics quality in a headless browser", () => {
  test("default, switch, remembered, and frame rates", { timeout: 180_000 }, async () => {
    const loaded = loadExampleAircraft();
    const { model } = compileExampleAircraft();
    let session: Session | undefined;
    const gateway = new Gateway({
      staticDir: SITE,
      realTimeFactor: () => session?.realTimeFactor,
    });
    session = new Session({
      profile: COPTER_TAILSITTER,
      launcher: new FakeLauncher({
        frameRateHz: 400,
        // A little under what the example needs to hover, so it stays near the pad in view.
        outputs: { motor1: 0.45, motor2: 0.45, motor3: 0.45, motor4: 0.45 },
      }),
      pacing: "real-time",
      openLog: () => new MemoryLogSink(),
      onState: gateway.onState,
      onFrame: gateway.onFrame,
    });
    gateway.setAircraft(describeAircraft(loaded.aircraft.name, loaded.skeleton, model));
    gateway.setFirmwareStatus({ armed: false, mode: "QHOVER" });
    const { url } = await gateway.start();
    cleanups.push(() => gateway.close());
    const flight = session.fly({
      model,
      spawn: tailsitterSpawn(model),
      pilot: gateway.pilotSource,
    });
    cleanups.push(async () => {
      session?.stop();
      await flight;
    });

    const browser = await chromium.launch({
      executablePath: chromiumPath as string,
      args: [
        "--no-sandbox",
        "--disable-dev-shm-usage",
        "--use-gl=angle",
        "--use-angle=swiftshader",
        "--enable-unsafe-swiftshader",
      ],
    });
    cleanups.push(() => browser.close());
    const ready =
      "window.__droneSim.aircraft !== undefined && window.__droneSim.framesRendered >= 10";
    const errors: string[] = [];
    const watch = (p: Page) => {
      p.on("pageerror", (e) => errors.push(e.message));
      p.on("console", (m) => m.type() === "error" && errors.push(m.text()));
    };
    const quality = (p: Page) => p.evaluate("window.__droneSim.graphics") as Promise<string>;

    // Desktop: high by default, then low, then back; the choice survives a reload.
    const context = await browser.newContext({ viewport: { width: 960, height: 600 } });
    const page = await context.newPage();
    watch(page);
    await page.goto(url);
    await waitForPage(page, ready, 30_000);
    expect(await quality(page)).toBe("high");
    expect(await page.locator("#graphics-button").innerText()).toBe("Graphics: high");
    // Aloft in the chase view, then (R: start over) standing on the pad.
    const shots = async (p: Page, name: string): Promise<void> => {
      if (shotDir === undefined) return;
      await p.screenshot({ path: `${shotDir}/${name}-chase.png` });
      await p.keyboard.press("r");
      await waitForPage(
        p,
        "window.__droneSim.heightM !== undefined && window.__droneSim.heightM < 1",
        10_000,
      ).catch(() => {});
      // The panels off, so the ground and the shadows show (the test sets style properties, which the CSP allows).
      await p.evaluate(
        "for (const id of ['beginner', 'hud-hint']) document.getElementById(id).style.display = 'none'",
      );
      await p.screenshot({ path: `${shotDir}/${name}-pad.png` });
      await p.evaluate(
        "for (const id of ['beginner', 'hud-hint']) document.getElementById(id).style.display = ''",
      );
    };
    await shots(page, "graphics-high");
    const high = await fps(page, 6000);

    await page.locator("#graphics-button").click();
    expect(await quality(page)).toBe("low");
    expect(await page.locator("#graphics-button").innerText()).toBe("Graphics: low");
    await new Promise((r) => setTimeout(r, 500));
    await shots(page, "graphics-low");
    const low = await fps(page, 6000);

    await page.reload();
    await waitForPage(page, ready, 30_000);
    expect(await quality(page)).toBe("low");
    await page.locator("#graphics-button").click();
    expect(await quality(page)).toBe("high");
    console.log(
      `graphics frame rates, SwiftShader software rendering, 960x600: high ${high.toFixed(1)} frames/s, low ${low.toFixed(1)} frames/s`,
    );
    expect(high).toBeGreaterThan(0);
    expect(low).toBeGreaterThan(0);

    // A phone: low by default (coarse pointer).
    const phone = await browser.newContext({
      viewport: { width: 740, height: 360 },
      hasTouch: true,
      isMobile: true,
      deviceScaleFactor: 2,
    });
    const phonePage = await phone.newPage();
    watch(phonePage);
    await phonePage.goto(url);
    await waitForPage(phonePage, ready, 30_000);
    expect(await quality(phonePage)).toBe("low");
    expect(await phonePage.locator("#touch-graphics").innerText()).toBe("Gfx: low");
    if (shotDir !== undefined) {
      await phonePage.screenshot({ path: `${shotDir}/graphics-phone-low.png` });
    }
    await phonePage.locator("#touch-graphics").tap();
    expect(await quality(phonePage)).toBe("high");
    await new Promise((r) => setTimeout(r, 800));
    if (shotDir !== undefined) {
      await phonePage.screenshot({ path: `${shotDir}/graphics-phone-high.png` });
    }
    console.log(
      `phone-sized page 740x360 @2x (software rendering): high ${(await fps(phonePage, 5000)).toFixed(1)} frames/s`,
    );
    expect(errors).toEqual([]);
  });
});
