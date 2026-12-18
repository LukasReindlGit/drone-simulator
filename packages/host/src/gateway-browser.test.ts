// A headless Chromium opens the page the gateway serves while the session flies on `FakeFirmware`
// (no SITL: the motors are held at one command, and the armed state and mode below are injected,
// not read from MAVLink). Runs only where a Chromium exists and the web app is built:
// scripts/web-e2e.sh sets up both and sets DRONE_SIM_CHROMIUM. Set DRONE_SIM_SCREENSHOT=<path> to
// keep a screenshot of the page.
import { fileURLToPath } from "node:url";
import { COPTER_TAILSITTER } from "@drone-sim/firmware-ardupilot";
import { chromium } from "playwright-core";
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
const screenshot = process.env.DRONE_SIM_SCREENSHOT;
const SITE = fileURLToPath(new URL("../../web/site", import.meta.url));

const cleanups: (() => Promise<void> | void)[] = [];
afterEach(async () => {
  for (const c of cleanups.splice(0).reverse()) await c();
});

interface DebugInfo {
  statesReceived: number;
  framesRendered: number;
  lastT?: number;
  lastPosNed?: number[];
  aircraft?: string;
}

describe.skipIf(chromiumPath === undefined)("the web app in a headless browser", () => {
  test("shows the aircraft and the session live while it flies", { timeout: 90_000 }, async () => {
    const loaded = loadExampleAircraft();
    const { model } = compileExampleAircraft();

    // The gateway and the session know each other through callbacks only.
    let session: Session | undefined;
    const gateway = new Gateway({
      staticDir: SITE,
      realTimeFactor: () => session?.realTimeFactor,
    });
    session = new Session({
      profile: COPTER_TAILSITTER,
      // Motors held at one command: the aircraft lifts off its tail and climbs, so the page has
      // something to follow. Not a flight controller.
      launcher: new FakeLauncher({
        frameRateHz: 400,
        outputs: { motor1: 0.8, motor2: 0.8, motor3: 0.8, motor4: 0.8 },
      }),
      pacing: "real-time",
      openLog: () => new MemoryLogSink(),
      onState: gateway.onState,
      onFrame: gateway.onFrame,
    });
    gateway.setAircraft(describeAircraft(loaded.aircraft.name, loaded.skeleton, model));
    gateway.setFirmwareStatus({ armed: true, mode: "QHOVER" });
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
      // The container is the sandbox. SwiftShader: WebGL without a GPU.
      args: [
        "--no-sandbox",
        "--disable-dev-shm-usage",
        "--use-gl=angle",
        "--use-angle=swiftshader",
        "--enable-unsafe-swiftshader",
      ],
    });
    cleanups.push(() => browser.close());
    const page = await browser.newPage({ viewport: { width: 960, height: 600 } });
    const errors: string[] = [];
    page.on("pageerror", (e) => errors.push(e.message));
    page.on("console", (m) => m.type() === "error" && errors.push(m.text()));

    // This test flies the advanced controls (arm key, throttle that stays); beginner mode is the
    // default and is checked at the end, in a page of its own.
    await page.addInitScript("localStorage.setItem('drone-sim-advanced', 'on')");
    // Low graphics: software rendering of the shadow map would starve the pilot timer on a loaded
    // machine, and this test is about the pilot loop (graphics-browser.test.ts covers high).
    await page.addInitScript("localStorage.setItem('drone-sim-graphics', 'low')");
    await page.goto(url);
    // The functions run in the browser, which this package has no types for: they are text.
    const debug = (): Promise<DebugInfo> =>
      page.evaluate("window.__droneSim") as Promise<DebugInfo>;

    // The page connects, learns the aircraft and receives snapshots.
    await waitForPage(
      page,
      "window.__droneSim.aircraft !== undefined && window.__droneSim.statesReceived >= 30 && window.__droneSim.framesRendered >= 5",
      30_000,
    );
    const early = await debug();
    expect(early.aircraft).toBe("x-tail-tailsitter");

    // The HUD shows the session state, armed, mode and a real-time factor near 1.
    await waitForPage(page, "document.getElementById('hud-rtf').textContent.endsWith('×')", 30_000);
    const text = (id: string) => page.locator(`#${id}`).innerText();
    expect(await text("hud-connection")).toBe("connected");
    expect(await text("hud-session")).toBe("flying");
    expect(await text("hud-armed")).toBe("armed");
    expect(await text("hud-mode")).toBe("QHOVER");
    const rtf = Number.parseFloat(await text("hud-rtf"));
    expect(rtf).toBeGreaterThan(0.8);
    expect(rtf).toBeLessThan(1.2);

    // The aircraft moves: it climbs (NED down decreases) as the simulation time advances.
    await waitForPage(
      page,
      `window.__droneSim.lastPosNed[2] < ${early.lastPosNed?.[2] ?? 0} - 0.2`,
      30_000,
    );
    const later = await debug();
    expect(later.lastT).toBeGreaterThan(early.lastT ?? Number.POSITIVE_INFINITY);

    // The canvas shows more than the background: the aircraft is drawn. Colours are quantised to
    // 16 levels per channel so that antialiasing does not count as colours.
    const colours = await page.evaluate(`(() => {
      const canvas = document.querySelector("#view");
      const copy = document.createElement("canvas");
      copy.width = canvas.width;
      copy.height = canvas.height;
      const ctx = copy.getContext("2d");
      ctx.drawImage(canvas, 0, 0);
      const px = ctx.getImageData(0, 0, copy.width, copy.height).data;
      const seen = new Set();
      for (let i = 0; i < px.length; i += 4) {
        seen.add((px[i] >> 4) | ((px[i + 1] >> 4) << 4) | ((px[i + 2] >> 4) << 8));
      }
      return seen.size;
    })()`);
    // Sky, ground, aircraft and outline are at least 5 colours; a blank or crashed canvas has 1 or 2.
    // (The toon style uses few flat colours: the CI software renderer drew exactly 8, so a higher
    // threshold made this flaky without checking anything more.)
    expect(colours).toBeGreaterThan(4);

    if (screenshot !== undefined) await page.screenshot({ path: screenshot });
    expect(errors).toEqual([]);

    // The keyboard flies (no gamepad here): Enter arms and W raises the throttle, which stays
    // where it is left (#22); the host gets pilot messages at about 50 Hz and the page shows the
    // mapping.
    expect(await page.locator("#pilot-mapping tr").count()).toBeGreaterThanOrEqual(12);
    expect(await text("pilot-source")).toBe("keyboard");
    await page.keyboard.down("Enter");
    await page.keyboard.up("Enter");
    await page.keyboard.down("KeyW");
    await waitForPage(page, "window.__droneSim.pilotMessagesSent > 10", 10_000);
    const first = gateway.pilotSeq;
    const t0 = Date.now();
    await new Promise((r) => setTimeout(r, 1000));
    // The page sends at about 50 Hz when it renders on time; software rendering in CI is slower, so
    // check the rate over the real elapsed time against 20 Hz, not a count in a fixed second.
    const perSecond = ((gateway.pilotSeq - first) * 1000) / (Date.now() - t0);
    expect(perSecond).toBeGreaterThan(20);
    expect(gateway.pilotSource.latest(0)).toMatchObject({ buttons: { arm: true, mode: 0 } });
    expect(gateway.pilotSource.latest(0).failsafe).toBeUndefined();
    // The throttle rises 0.5 per second of held key, counted in rendered frames: a slow machine
    // (software rendering in CI) needs longer than a fixed second, so wait until it is past 0.5.
    const rampDeadline = Date.now() + 5000;
    while (gateway.pilotSource.latest(0).throttle <= 0.5 && Date.now() < rampDeadline) {
      await new Promise((r) => setTimeout(r, 50));
    }
    await page.keyboard.up("KeyW");
    // Past 0.5 now. Let go: it stays.
    await new Promise((r) => setTimeout(r, 100));
    const held = gateway.pilotSource.latest(0).throttle;
    expect(held).toBeGreaterThan(0.5);
    await new Promise((r) => setTimeout(r, 500));
    expect(gateway.pilotSource.latest(0).throttle).toBe(held);
    // Space: the centre, which holds the height.
    await page.keyboard.press("Space");
    await new Promise((r) => setTimeout(r, 200));
    expect(gateway.pilotSource.latest(0).throttle).toBe(0.5);

    // Stopping the session is visible too.
    session.stop();
    await flight;
    await waitForPage(
      page,
      "document.getElementById('hud-session').textContent === 'idle'",
      10_000,
    );

    // Beginner mode (#32) is the default for a first visit: big buttons, everyday words, a hint;
    // the advanced switch brings today's panel back and is remembered. (A page of its own, after
    // the flight: two pages would both feed the gateway's one pilot input.)
    const fresh = await browser.newPage({ viewport: { width: 1280, height: 720 } });
    await fresh.goto(url);
    await waitForPage(fresh, "window.__droneSim.aircraft !== undefined", 30_000);
    expect(await fresh.evaluate("window.__droneSim.beginner")).toBe(true);
    expect(await fresh.locator("#takeoff-button").isVisible()).toBe(true);
    expect(await fresh.locator("#land-button").isVisible()).toBe(true);
    expect(await fresh.locator("#beginner-first").innerText()).toBe("Press T to take off");
    for (const hidden of ["#pilot", "#throttle", "#hud-armed", "#hud-mode"]) {
      expect(await fresh.locator(hidden).isVisible()).toBe(false);
    }
    const visibleText = await fresh.evaluate("document.body.innerText");
    expect(visibleText).not.toMatch(/QHOVER|QLOITER|QLAND|disarm|throttle/i);
    // The full key list is one click away and in plain words.
    await fresh.locator("#beginner-keys summary").click();
    expect(await fresh.locator("#beginner-mapping").innerText()).toMatch(/Take off/);
    if (screenshot !== undefined) {
      await fresh.screenshot({ path: screenshot.replace(/\.png$/, "-beginner.png") });
    }
    await fresh.keyboard.press("KeyT");
    expect(await fresh.evaluate("window.__droneSim.takeOffsRequested")).toBe(1);
    await fresh.keyboard.press("KeyL");
    expect(await fresh.evaluate("window.__droneSim.landsRequested")).toBe(1);
    // Advanced controls: today's screen, remembered across a reload.
    await fresh.locator("#advanced-toggle").click();
    expect(await fresh.locator("#pilot").isVisible()).toBe(true);
    expect(await fresh.locator("#takeoff-button").isVisible()).toBe(false);
    await fresh.reload();
    await waitForPage(fresh, "window.__droneSim.aircraft !== undefined", 30_000);
    expect(await fresh.evaluate("window.__droneSim.beginner")).toBe(false);
    expect(await fresh.locator("#pilot").isVisible()).toBe(true);
    await fresh.close();
  });
});
