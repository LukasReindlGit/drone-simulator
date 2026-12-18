// The phone controls (#26) in a headless Chromium with an emulated touch device: simulated
// multi-touch (Chrome DevTools `Input.dispatchTouchEvent`, which makes real Pointer Events with
// one id per finger) arms, raises the throttle, rolls and pitches, lands and cancels, and the test
// reads what the gateway received. The session flies on `FakeFirmware` (as gateway-browser.test.ts):
// this checks the input path from the screen to the host, not a flight. Runs only where a Chromium
// exists and the web app is built (scripts/web-e2e.sh). Set DRONE_SIM_TOUCH_SCREENSHOT=<dir> to
// keep screenshots of the phone layout (landscape and the portrait warning).
import { fileURLToPath } from "node:url";
import { COPTER_TAILSITTER } from "@drone-sim/firmware-ardupilot";
import { type CDPSession, chromium, type Page } from "playwright-core";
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
const shotDir = process.env.DRONE_SIM_TOUCH_SCREENSHOT;
const SITE = fileURLToPath(new URL("../../web/site", import.meta.url));
/** The stick radius of the page (packages/web/src/touch-sticks.ts), px. */
const R = 70;

const cleanups: (() => Promise<void> | void)[] = [];
afterEach(async () => {
  for (const c of cleanups.splice(0).reverse()) await c();
});

const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));

interface Finger {
  x: number;
  y: number;
  id: number;
}

/** Sends the fingers that are down right now (an empty list lifts them all). */
class Touches {
  constructor(private readonly cdp: CDPSession) {}

  private send(type: "touchStart" | "touchMove" | "touchEnd" | "touchCancel", fingers: Finger[]) {
    return this.cdp.send("Input.dispatchTouchEvent", {
      type,
      touchPoints: fingers.map((f) => ({ x: f.x, y: f.y, id: f.id })),
    });
  }
  start(fingers: Finger[]) {
    return this.send("touchStart", fingers);
  }
  move(fingers: Finger[]) {
    return this.send("touchMove", fingers);
  }
  /** Lifts the fingers listed (none listed: all of them). */
  end(lifted: Finger[] = []) {
    return this.send("touchEnd", lifted);
  }
  cancel() {
    return this.send("touchCancel", []);
  }
}

describe.skipIf(chromiumPath === undefined)("the phone controls in a headless browser", () => {
  test(
    "two thumbs fly: arm, throttle, roll and pitch together, land, cancel",
    {
      timeout: 120_000,
    },
    async () => {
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
          outputs: { motor1: 0.8, motor2: 0.8, motor3: 0.8, motor4: 0.8 },
        }),
        pacing: "real-time",
        openLog: () => new MemoryLogSink(),
        onState: gateway.onState,
        onFrame: gateway.onFrame,
      });
      gateway.setAircraft(describeAircraft("x-wing-tailsitter", loaded.skeleton, model));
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

      // A phone, landscape: about 6" (740 x 360 CSS px), touch, coarse pointer.
      const context = await browser.newContext({
        viewport: { width: 740, height: 360 },
        hasTouch: true,
        isMobile: true,
        deviceScaleFactor: 2,
      });
      // This part flies the advanced layout (arm, modes, a throttle that stays); beginner mode, the
      // default, is checked further down in a context of its own.
      await context.addInitScript("localStorage.setItem('drone-sim-advanced', 'on')");
      const page: Page = await context.newPage();
      const errors: string[] = [];
      page.on("pageerror", (e) => errors.push(e.message));
      page.on("console", (m) => m.type() === "error" && errors.push(m.text()));
      await page.goto(url);
      await waitForPage(
        page,
        "window.__droneSim.aircraft !== undefined && window.__droneSim.framesRendered >= 5",
        30_000,
      );
      const cdp = await context.newCDPSession(page);
      const touch = new Touches(cdp);
      const latest = () => gateway.pilotSource.latest(0);
      // Long enough for a pilot message after the touch even on a loaded machine (150 ms was not).
      const settle = () => sleep(400);

      // The touch UI shows by itself on a touch device; the key table is out of the way.
      expect(await page.evaluate("document.body.dataset.touch")).toBe("true");
      expect(await page.locator("#touch").isVisible()).toBe(true);
      expect(await page.locator("#pilot").isVisible()).toBe(false);
      expect(await page.locator("#touch-rotate").isVisible()).toBe(false);
      // Nothing scrolls or zooms: the page is exactly the viewport.
      expect(await page.evaluate("document.documentElement.scrollHeight <= innerHeight")).toBe(
        true,
      );
      expect(await page.evaluate("document.documentElement.scrollWidth <= innerWidth")).toBe(true);

      // The buttons are big enough for a thumb (at least 48 CSS px) and in the middle.
      for (const id of ["touch-arm", "touch-disarm", "touch-camera", "touch-reset"]) {
        const box = await page.locator(`#${id}`).boundingBox();
        expect(box?.height ?? 0).toBeGreaterThanOrEqual(48);
        expect(box?.width ?? 0).toBeGreaterThanOrEqual(48);
      }

      // Arm with a tap, pick a mode with another.
      await page.locator("#touch-arm").tap();
      await page.locator('#touch-modes button[data-mode="1"]').tap();
      await sleep(300);
      expect(latest()).toMatchObject({ buttons: { arm: true, mode: 1 }, throttle: 0 });
      expect(await page.evaluate("window.__droneSim.pilotMessagesSent")).toBeGreaterThan(5);
      expect(await page.evaluate("document.querySelector('#pilot-source').textContent")).toBe(
        "touch",
      );

      // Both thumbs at once. Left: throttle up by one radius (+0.5) and yaw right by half a radius;
      // right: roll right fully, pitch forward (finger up) by half a radius.
      const left = { x: 120, y: 250, id: 1 };
      const right = { x: 620, y: 250, id: 2 };
      await touch.start([left, right]);
      await touch.move([
        { ...left, x: left.x + R / 2, y: left.y - R },
        { ...right, x: right.x + R, y: right.y - R / 2 },
      ]);
      await settle();
      let input = latest();
      expect(input.throttle).toBeCloseTo(0.5, 2);
      expect(input.yaw).toBeCloseTo(0.4 / 0.9, 2);
      expect(input.roll).toBe(1);
      expect(input.pitch).toBeCloseTo(-0.4 / 0.9, 2);
      expect(input.failsafe).toBeUndefined();
      if (shotDir !== undefined) await page.screenshot({ path: `${shotDir}/phone-landscape.png` });

      // The right finger slides far off its stick and off the screen: it keeps the stick, clamped.
      await touch.move([
        { ...left, x: left.x + R / 2, y: left.y - R },
        { ...right, x: right.x + 100, y: right.y - 400 },
      ]);
      await settle();
      expect(latest()).toMatchObject({ roll: 1, pitch: -1 });

      // Only the right finger lifts: it springs back, the left one still flies.
      await touch.end([{ ...right, x: right.x + 100, y: right.y - 400 }]);
      await settle();
      input = latest();
      expect(input).toMatchObject({ roll: 0, pitch: 0 });
      expect(input.yaw).toBeCloseTo(0.4 / 0.9, 2);
      expect(input.throttle).toBeCloseTo(0.5, 2);
      // The left finger lifts too: yaw springs back, the throttle stays where it was left.
      await touch.end();
      await settle();
      input = latest();
      expect(input).toMatchObject({ roll: 0, pitch: 0, yaw: 0 });
      expect(input.throttle).toBeCloseTo(0.5, 2);

      // Land: the Land button, and the throttle down by a radius (a new touch moves relatively).
      await page.locator('#touch-modes button[data-mode="2"]').tap();
      await touch.start([{ x: 150, y: 120, id: 3 }]);
      await touch.move([{ x: 150, y: 120 + R, id: 3 }]);
      await settle();
      expect(latest().throttle).toBeCloseTo(0, 2);
      expect(latest().buttons.mode).toBe(2);
      await touch.end();

      // A cancelled touch (rotation, a system gesture) sends neutral sticks at once.
      await touch.start([
        { x: 120, y: 250, id: 4 },
        { x: 620, y: 250, id: 5 },
      ]);
      await touch.move([
        { x: 120 + R, y: 250, id: 4 },
        { x: 620 - R, y: 250 - R, id: 5 },
      ]);
      await settle();
      expect(latest()).toMatchObject({ yaw: 1, roll: -1, pitch: -1 });
      await touch.cancel();
      await settle();
      expect(latest()).toMatchObject({ yaw: 0, roll: 0, pitch: 0 });

      // The same for a page that goes to the background.
      await touch.start([{ x: 620, y: 250, id: 6 }]);
      await touch.move([{ x: 620 + R, y: 250, id: 6 }]);
      await settle();
      expect(latest().roll).toBe(1);
      await page.evaluate(`(() => {
      Object.defineProperty(document, "hidden", { configurable: true, value: true });
      document.dispatchEvent(new Event("visibilitychange"));
    })()`);
      await settle();
      expect(latest().roll).toBe(0);
      await page.evaluate(
        `Object.defineProperty(document, "hidden", { configurable: true, value: false })`,
      );
      await touch.end();

      // Full screen and the wake lock were asked for on the first touch; whatever the browser said,
      // the page flew on (graceful degradation).
      expect(await page.evaluate("document.body.dataset.fullscreen")).toMatch(/^(true|false)$/);
      expect(await page.evaluate("document.body.dataset.wakeLock")).toMatch(/^(true|false)$/);

      // Frame rate with the CPU slowed down 4x, a mid-range phone's order of magnitude. Software
      // rendering (SwiftShader) in a container is not a phone's GPU: the number is reported, not a
      // pass mark; the page only has to keep drawing.
      await cdp.send("Emulation.setCPUThrottlingRate", { rate: 4 });
      const f0 = (await page.evaluate("window.__droneSim.framesRendered")) as number;
      await sleep(3000);
      const f1 = (await page.evaluate("window.__droneSim.framesRendered")) as number;
      console.log(`touch-browser: ${((f1 - f0) / 3).toFixed(1)} frames/s with the CPU slowed 4x`);
      expect(f1).toBeGreaterThan(f0);
      await cdp.send("Emulation.setCPUThrottlingRate", { rate: 1 });

      // Switch the touch controls off by hand and on again.
      await page.locator("#touch-toggle").tap();
      expect(await page.evaluate("document.body.dataset.touch")).toBe("false");
      expect(await page.locator("#touch").isVisible()).toBe(false);
      expect(await page.locator("#pilot").isVisible()).toBe(true);
      await page.locator("#touch-toggle").tap();
      expect(await page.evaluate("document.body.dataset.touch")).toBe("true");
      expect(errors).toEqual([]);

      // Beginner mode (#32), the default: Take off and Land buttons instead of arm and modes, and a
      // left stick that climbs and descends and springs back to "hold height".
      // (The advanced page goes first: two pages would both feed the gateway's one pilot input.)
      await context.close();
      const beginnerContext = await browser.newContext({
        viewport: { width: 740, height: 360 },
        hasTouch: true,
        isMobile: true,
        deviceScaleFactor: 2,
      });
      const bPage = await beginnerContext.newPage();
      await bPage.goto(url);
      await waitForPage(
        bPage,
        "window.__droneSim.aircraft !== undefined && window.__droneSim.framesRendered >= 5",
        30_000,
      );
      expect(await bPage.evaluate("window.__droneSim.beginner")).toBe(true);
      expect(await bPage.locator("#touch-buttons").isVisible()).toBe(false);
      for (const id of ["touch-takeoff", "touch-land"]) {
        const box = await bPage.locator(`#${id}`).boundingBox();
        expect(box?.height ?? 0).toBeGreaterThanOrEqual(48);
        expect(box?.width ?? 0).toBeGreaterThanOrEqual(48);
      }
      expect(await bPage.locator("#touch-first").innerText()).toBe("Tap Take off to fly");
      const bTouch = new Touches(await beginnerContext.newCDPSession(bPage));
      // Finger up by a radius: climb (0.5 + 0.25); let go: back to the hold position, no memory.
      await bTouch.start([{ x: 120, y: 250, id: 1 }]);
      // (Polled: a loaded machine delivers the pilot messages late.)
      const throttleIs = async (want: number) => {
        const seen: number[] = [];
        for (let i = 0; i < 60; i++) {
          const t = latest().throttle;
          if (seen.at(-1) !== t) seen.push(t);
          if (Math.abs(t - want) < 0.005) return;
          await sleep(50);
        }
        throw new Error(`throttle never reached ${want}; saw ${seen.join(", ")}`);
      };
      await bTouch.move([{ x: 120, y: 250 - R, id: 1 }]);
      await throttleIs(0.75);
      await bTouch.move([{ x: 120, y: 250 + R, id: 1 }]);
      await throttleIs(0.35);
      await bTouch.end();
      await throttleIs(0.5);
      if (shotDir !== undefined) {
        await bPage.screenshot({ path: `${shotDir}/phone-landscape-beginner.png` });
      }
      // This flight (a fake firmware) never reports "ready to arm" and nothing was started: Take
      // off waits and Land has nothing to land. The buttons doing their jobs is flown on SITL
      // (scripts/fly-e2e.sh).
      expect(await bPage.locator("#touch-takeoff").isDisabled()).toBe(true);
      expect(await bPage.locator("#touch-land").isDisabled()).toBe(true);
      expect(errors).toEqual([]);

      // Portrait: the page asks for landscape.
      const portrait = await browser.newContext({
        viewport: { width: 360, height: 740 },
        hasTouch: true,
        isMobile: true,
        deviceScaleFactor: 2,
      });
      const page2 = await portrait.newPage();
      await page2.goto(url);
      await waitForPage(page2, "window.__droneSim.framesRendered >= 2", 30_000);
      expect(await page2.locator("#touch-rotate").isVisible()).toBe(true);
      if (shotDir !== undefined) await page2.screenshot({ path: `${shotDir}/phone-portrait.png` });
    },
  );
});
