// The deliverable of #22, end to end: `scripts/fly.sh` runs (real ArduPlane SITL and the host), a
// headless Chromium opens the page and flies with key events only: arm, take off, fly more than
// 5 m away from the pad, land, disarm; then R resets the flight to the pad and C switches the
// camera. Everything asserted is what the page received (`window.__droneSim`, the HUD), not the
// host's internals.
//
// Skipped unless DRONE_SIM_FLY_URL (the URL fly.sh printed) and DRONE_SIM_CHROMIUM are set:
// scripts/fly-e2e.sh starts fly.sh and runs this file in the browser image (docker/browser).
// DRONE_SIM_SCREENSHOT=<path> keeps a screenshot of the flight (and <path>-pilot.png of the
// pilot's view).
//
// Remote mode (#28, `scripts/fly-e2e.sh --remote`, DRONE_SIM_FLY_PASSWORD_FILE set): without a
// login the page, the assets and the WebSocket are refused; the browser logs in through the login
// page (a wrong password first), a second browser that logs in meanwhile is told someone else is
// flying, the flight and the reset (a restarted host) work with the one login, and the pilot logs
// out at the end. The response headers observed are printed.
import { readFileSync } from "node:fs";
import type { SessionMessage } from "@drone-sim/protocol";
import { type Browser, chromium, type Page } from "playwright-core";
import { describe, expect, test } from "vitest";

const url = process.env.DRONE_SIM_FLY_URL;
const chromiumPath = process.env.DRONE_SIM_CHROMIUM;
const screenshot = process.env.DRONE_SIM_SCREENSHOT;
const passwordFile = process.env.DRONE_SIM_FLY_PASSWORD_FILE;

/** Logs in through the login page with a wrong password first; returns the response headers seen. */
async function logIn(page: Page, appUrl: string, password: string): Promise<string[]> {
  const seen: string[] = [];
  page.on("response", (r) => {
    const path = new URL(r.url()).pathname;
    if (!path.endsWith("/login") && !path.endsWith("/sim/")) return;
    const headers = Object.entries(r.headers())
      .filter(([name]) => !["date", "content-length", "connection", "keep-alive"].includes(name))
      .map(([name, value]) => `${name}: ${value}`)
      .sort();
    seen.push(`${r.request().method()} ${path} → ${r.status()}\n    ${headers.join("\n    ")}`);
  });
  // The app sends a browser without a login to the login page.
  await page.goto(appUrl);
  expect(page.url()).toBe(`${appUrl}login`);
  await page.fill("#password", "not the password");
  await Promise.all([page.waitForURL(`${appUrl}login`), page.click("button[type=submit]")]);
  expect(await page.locator("#message").innerText()).toBe("Wrong password.");
  // One attempt per second per client address.
  await sleep(1100);
  await page.fill("#password", password);
  await Promise.all([page.waitForURL(appUrl), page.click("button[type=submit]")]);
  const [cookie] = await page.context().cookies();
  expect(cookie).toMatchObject({
    name: "drone_sim_session",
    path: "/sim/",
    httpOnly: true,
    secure: true,
    sameSite: "Strict",
  });
  return seen;
}

/** Nothing works without a login: the assets, `auth` and the WebSocket are refused. */
async function refusedWithoutLogin(browser: Browser, appUrl: string): Promise<void> {
  const anonymous = await browser.newPage();
  try {
    expect((await anonymous.request.get(`${appUrl}auth`)).status()).toBe(401);
    const page = await anonymous.request.get(appUrl, { maxRedirects: 0 });
    expect(page.status()).toBe(303);
    expect(page.headers().location).toBe("/sim/login");
    await anonymous.goto(`${appUrl}login`);
    const socket = await anonymous.evaluate(
      (u) =>
        new Promise<string>((resolve) => {
          const ws = new WebSocket(u);
          ws.onopen = () => resolve("open");
          ws.onclose = (e) => resolve(`closed ${e.code}`);
        }),
      `${appUrl.replace("http", "ws")}ws`,
    );
    expect(socket).toBe("closed 1006");
  } finally {
    await anonymous.close();
  }
}

interface DebugInfo {
  statesReceived: number;
  lastT?: number;
  lastPosNed?: [number, number, number];
  lastVelNed?: [number, number, number];
  heightM?: number;
  aircraft?: string;
  session?: SessionMessage;
  throttle?: number;
  camera: string;
  resetsSent: number;
  connections: number;
}

const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));

describe.skipIf(url === undefined || chromiumPath === undefined)("flying with the keyboard", () => {
  test(
    "arm, take off, fly 5 m away, land, disarm; reset; camera",
    { timeout: 600_000 },
    async () => {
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
      const log: string[] = [];
      const errors: string[] = [];
      let page: Page | undefined;
      // What the page received, sampled every 100 ms by `watch`.
      let d: DebugInfo | undefined;
      let maxHeightM = 0;
      let crashed = false;
      let resetSent = false;
      let reconnectErrors = 0;
      let start: [number, number, number] | undefined;
      let maxDistanceM = 0;
      let headersSeen: string[] = [];
      const distance = (p: readonly [number, number, number] | undefined) =>
        p === undefined || start === undefined ? 0 : Math.hypot(p[0] - start[0], p[1] - start[1]);
      const note = (text: string) =>
        log.push(
          `${d?.lastT?.toFixed(1) ?? "?"}s ${text} (height ${d?.heightM?.toFixed(2)} m, ${distance(d?.lastPosNed).toFixed(1)} m from the pad, throttle ${d?.throttle?.toFixed(2)})`,
        );
      try {
        page = await browser.newPage({ viewport: { width: 1280, height: 720 } });
        const p = page;
        if (passwordFile !== undefined) {
          await refusedWithoutLogin(browser, url as string);
          // The wrong password's 401 is logged by Chromium too: errors count from the login on.
          headersSeen = await logIn(p, url as string, readFileSync(passwordFile, "utf8").trim());
        }
        p.on("pageerror", (e) => errors.push(e.message));
        p.on("console", (m) => {
          if (m.type() !== "error") return;
          // While the host restarts after R, the page's reconnect attempts fail and Chromium logs
          // each one: expected, and counted apart.
          if (resetSent && m.text().startsWith("WebSocket connection to")) reconnectErrors++;
          else errors.push(m.text());
        });
        if (passwordFile === undefined) await p.goto(url as string);

        const read = async () => {
          d = (await p.evaluate("window.__droneSim")) as DebugInfo;
          if (d.session?.state === "crashed") crashed = true;
          maxHeightM = Math.max(maxHeightM, d.heightM ?? 0);
          maxDistanceM = Math.max(maxDistanceM, distance(d.lastPosNed));
          return d;
        };
        const waitFor = async (what: string, cond: (d: DebugInfo) => boolean, wallS: number) => {
          const t0 = performance.now();
          for (;;) {
            const now = await read();
            if (cond(now)) break;
            if (crashed)
              throw new Error(`crashed while waiting for: ${what}: ${now.session?.detail}`);
            if (performance.now() - t0 > wallS * 1000) throw new Error(`timeout: ${what}`);
            await sleep(100);
          }
          note(what);
        };
        const hud = (id: string) => p.locator(`#${id}`).innerText();
        /** Holds a key until `cond` holds (checked every 100 ms), then lets go. */
        const holdUntil = async (
          key: string,
          what: string,
          cond: (d: DebugInfo) => boolean,
          wallS: number,
        ) => {
          await p.keyboard.down(key);
          try {
            await waitFor(what, cond, wallS);
          } finally {
            await p.keyboard.up(key);
          }
        };
        const tap = async (key: string) => {
          await p.keyboard.down(key);
          await sleep(80);
          await p.keyboard.up(key);
        };

        // The page connects, the firmware starts (fast-forwarded) and passes its pre-arm checks.
        await waitFor(
          "aircraft and flight",
          (x) => x.aircraft !== undefined && x.session?.state === "flying",
          120,
        );
        if (passwordFile !== undefined) {
          // A second browser logs in while this one flies: it is told to wait, this one flies on.
          expect(await p.locator("#logout-button").isVisible()).toBe(true);
          const second = await browser.newPage({ viewport: { width: 1280, height: 720 } });
          await sleep(1100);
          await logIn(second, url as string, readFileSync(passwordFile, "utf8").trim());
          for (let i = 0; i < 50; i++) {
            const info = (await second.evaluate("window.__droneSim")) as {
              linkMessage?: string;
            };
            if (info.linkMessage !== undefined) break;
            await sleep(100);
          }
          expect(await second.locator("#hud-hint").innerText()).toMatch(
            /Someone else is flying right now/,
          );
          await second.close();
          note("a second browser was turned away");
          expect((await read()).session?.state).toBe("flying");
        }
        await waitFor("ready to arm", (x) => x.session?.ready_to_arm === true, 180);
        start = d?.lastPosNed;
        expect(await hud("hud-hint")).toMatch(/Press Enter to arm/);
        expect(await p.locator("#pilot-mapping tr").count()).toBeGreaterThanOrEqual(12);

        // Arm with Enter: the firmware reports it.
        await tap("Enter");
        await waitFor("armed", (x) => x.session?.armed === true, 20);
        expect(await hud("hud-armed")).toBe("armed");
        expect(d?.session?.mode).toBe("QHOVER");

        // Take off: W raises the throttle, which stays where it is left; climb to 3 m, Space holds.
        await holdUntil("KeyW", "throttle up", (x) => (x.throttle ?? 0) >= 0.75, 10);
        await waitFor("climbed to 3 m", (x) => (x.heightM ?? 0) >= 3, 60);
        await tap("Space");
        await waitFor("holding height", (x) => x.throttle === 0.5, 5);
        expect(await hud("hud-altitude")).toMatch(/^\d+\.\d m$/);

        // QLOITER (2) holds the position when the sticks are centred; ↑ flies forward.
        await tap("Digit2");
        await waitFor("QLOITER", (x) => x.session?.mode === "QLOITER", 20);
        await holdUntil("ArrowUp", "6 m from the pad", (x) => distance(x.lastPosNed) >= 6, 60);
        expect(await hud("hud-speed")).toMatch(/^\d+\.\d m\/s$/);
        if (screenshot !== undefined) await p.screenshot({ path: screenshot });
        // C: the pilot's view from the ground, for the second screenshot; then back to the chase.
        await tap("KeyC");
        await waitFor("pilot view", (x) => x.camera === "pilot", 5);
        await sleep(500);
        if (screenshot !== undefined) {
          await p.screenshot({ path: screenshot.replace(/\.png$/, "-pilot.png") });
        }
        await tap("KeyC");
        await tap("KeyC");
        await waitFor("chase view again", (x) => x.camera === "chase", 5);
        await waitFor(
          "stopped",
          (x) => Math.hypot(...((x.lastVelNed ?? [9, 9, 9]).slice(0, 2) as [number, number])) < 0.3,
          30,
        );

        // Land: S eases the throttle a little below the centre, as a pilot would, and the aircraft
        // sinks onto the grass. (Throttle right down descends at about 2 m/s: that is a crash.)
        await holdUntil("KeyS", "throttle down", (x) => (x.throttle ?? 1) <= 0.35, 10);
        await waitFor(
          "landed",
          (x) => (x.heightM ?? 1) < 0.05 && Math.abs(x.lastVelNed?.[2] ?? 1) < 0.05,
          90,
        );
        const landedAt = distance(d?.lastPosNed);
        await sleep(1500);
        // Disarm with Backspace (the firmware may have disarmed by itself after landing).
        await tap("Backspace");
        await waitFor("disarmed", (x) => x.session?.armed === false, 30);
        expect(landedAt).toBeGreaterThanOrEqual(5);
        expect(maxHeightM).toBeGreaterThan(2.5);
        expect(crashed).toBe(false);

        // R: back on the pad, with a fresh firmware (the host restarts: a new connection).
        const connections = d?.connections ?? 0;
        resetSent = true;
        await tap("KeyR");
        await waitFor("reconnected", (x) => x.connections > connections, 60);
        await waitFor(
          "back on the pad",
          (x) =>
            x.session?.state === "flying" &&
            x.lastPosNed !== undefined &&
            Math.hypot(x.lastPosNed[0], x.lastPosNed[1]) < 0.2,
          120,
        );
        expect(d?.session?.armed).not.toBe(true);
        expect(errors).toEqual([]);

        if (passwordFile !== undefined) {
          // The login survived the host's restart (the reset); now log out: back to the login.
          await Promise.all([p.waitForURL(`${url}login`), p.click("#logout-button")]);
          note("logged out");
          await p.goto(url as string);
          expect(p.url()).toBe(`${url}login`);
        }
      } finally {
        console.info(
          [
            "fly-e2e:",
            ...log.map((l) => `  ${l}`),
            `  max height ${maxHeightM.toFixed(2)} m, max distance ${maxDistanceM.toFixed(1)} m, crashed: ${crashed}`,
            `  last session: ${JSON.stringify(d?.session)}`,
            `  page errors: ${JSON.stringify(errors)}, failed reconnects during the reset: ${reconnectErrors}`,
            ...(headersSeen.length === 0
              ? []
              : ["  response headers observed:", ...headersSeen.map((h) => `  ${h}`)]),
          ].join("\n"),
        );
        await browser.close();
      }
    },
  );
});
