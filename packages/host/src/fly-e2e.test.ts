// The deliverable of #22 and #32, end to end: `scripts/fly.sh` runs (real ArduPlane SITL and the
// host), a headless Chromium opens the page (beginner mode, the default) and flies with key events
// only: T takes off (height 2.5 m or more), the arrow keys fly more than 5 m away from the pad, L
// lands and the motors stop with no crash; then R resets the flight to the pad and C switches the
// camera. Between the arrow keys and L (#37): F climbs, tips over and flies as a plane (30 m or
// more forward, the page's text and key table change), H brings it back to hover. A phone-emulated second test does the same with the Take off and Land buttons and the
// touch sticks (not in remote mode). Everything asserted is what the page received (`window.__droneSim`, the HUD), not the
// host's internals.
//
// Skipped unless DRONE_SIM_FLY_URL (the URL fly.sh printed) and DRONE_SIM_CHROMIUM are set:
// scripts/fly-e2e.sh starts fly.sh and runs this file in the browser image (docker/browser).
// DRONE_SIM_SCREENSHOT=<path> keeps a screenshot of the flight (and <path>-pilot.png of the
// pilot's view, <path>-flaps.png of the side view in flight with the X-tail flaps, #35).
//
// Remote mode (#28, `scripts/fly-e2e.sh --remote`, DRONE_SIM_FLY_PASSWORD_FILE set): without a
// login the page, the assets and the WebSocket are refused; the browser logs in through the login
// page (a wrong password first), a second browser that logs in meanwhile takes over the flight and
// the first page is told it was replaced (#32), the flight and the reset (a restarted host) work
// with the one login, and the pilot logs out at the end. The response headers observed are printed.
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
  aero?: { level: string; stale: boolean; solver?: string };
  session?: SessionMessage;
  throttle?: number;
  camera: string;
  resetsSent: number;
  connections: number;
  beginner: boolean;
  assistPhase: string;
  assistText: string;
  linkMessage?: string;
  flapAngles?: number[];
  maxFlapAngleRad: number;
}

const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));

/** Waits until the page has an open connection to the host. */
async function waitForSecond(page: Page): Promise<void> {
  for (let i = 0; i < 100; i++) {
    const info = (await page.evaluate("window.__droneSim")) as { connections: number };
    if (info.connections >= 1) return;
    await sleep(100);
  }
  throw new Error("the second page never connected");
}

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

        let lastSignature = "";
        const read = async () => {
          d = (await p.evaluate("window.__droneSim")) as DebugInfo;
          if (d.session?.state === "crashed") crashed = true;
          // What the firmware reports and what the assist does, each time one of them changes: the
          // timeline that explains a take-off that did not happen.
          const s = d.session;
          const signature = `${s?.armed}|${s?.mode}|${s?.ready_to_arm}|${s?.text}|${d.assistPhase}`;
          if (signature !== lastSignature) {
            lastSignature = signature;
            note(
              `armed=${s?.armed} mode=${s?.mode} ready=${s?.ready_to_arm} phase=${d.assistPhase} text=${JSON.stringify(s?.text)}`,
            );
          }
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
        // fly.sh baked the example first (#15): the host flies that bake, and the page says so.
        const shown = (await p.evaluate("window.__droneSim")) as DebugInfo;
        expect(shown.aero).toMatchObject({ level: "quick", stale: false });
        expect(await p.locator("#hud-aero").textContent()).toBe("quick bake");
        if (passwordFile !== undefined) {
          // A second browser logs in while this one is open (#32: one shared password, so a new
          // login is the owner and takes over): the second one flies, this one is told it was
          // replaced.
          expect(await p.locator("#logout-button").isVisible()).toBe(true);
          const second = await browser.newPage({ viewport: { width: 1280, height: 720 } });
          await sleep(1100);
          await logIn(second, url as string, readFileSync(passwordFile, "utf8").trim());
          const linkMessage = async (page: Page) =>
            ((await page.evaluate("window.__droneSim")) as { linkMessage?: string }).linkMessage;
          for (let i = 0; i < 50 && (await linkMessage(p)) === undefined; i++) await sleep(100);
          expect(await linkMessage(p)).toMatch(/replaced/);
          expect(await p.locator("#hud-hint").innerText()).toMatch(/replaced/);
          await waitForSecond(second);
          expect(await linkMessage(second)).toBeUndefined();
          note("a second login took over; the first page was told");
          // Reloading the first page takes the flight back (and tells the second one).
          await p.reload();
          for (let i = 0; i < 50 && (await linkMessage(second)) === undefined; i++)
            await sleep(100);
          expect(await linkMessage(second)).toMatch(/replaced/);
          await second.close();
        }
        await waitFor("ready to arm", (x) => x.session?.ready_to_arm === true, 180);
        start = d?.lastPosNed;
        // Beginner mode is the default: plain words, one button, no key table (#32).
        expect(d?.beginner).toBe(true);
        expect(await hud("hud-hint")).toBe("Ready. Press T to take off.");
        expect(await p.locator("#takeoff-button").isEnabled()).toBe(true);
        expect(await p.locator("#pilot").isVisible()).toBe(false);
        expect(await p.locator("#beginner-first").innerText()).toBe("Press T to take off");
        if (screenshot !== undefined) {
          await p.screenshot({ path: screenshot.replace(/\.png$/, "-beginner.png") });
        }
        // C: the side view of the aircraft standing on the pad (#40); then back to the chase.
        await tap("KeyC");
        await waitFor("side view", (x) => x.camera === "side", 5);
        await sleep(1500);
        if (screenshot !== undefined) {
          await p.screenshot({ path: screenshot.replace(/\.png$/, "-side.png") });
        }
        for (const next of ["pilot", "top", "chase"]) {
          await tap("KeyC");
          await waitFor(`${next} view`, (x) => x.camera === next, 5);
        }

        // T does everything: arm, the hover mode, climb to about 3 m and hold it.
        await tap("KeyT");
        await waitFor("armed", (x) => x.session?.armed === true, 30);
        await waitFor("hovering", (x) => x.assistPhase === "hovering", 90);
        expect(d?.heightM ?? 0).toBeGreaterThanOrEqual(2.5);
        expect(await hud("hud-hint")).toBe("Hovering. Use the arrow keys to fly");
        expect(await hud("hud-altitude")).toMatch(/^\d+\.\d m$/);
        // W climbs while held; let go and it holds the new height (the throttle springs back).
        const before = d?.heightM ?? 0;
        await holdUntil("KeyW", "1 m higher", (x) => (x.heightM ?? 0) >= before + 1, 30);
        await waitFor("throttle back at the centre", (x) => x.throttle === 0.5, 5);
        await waitFor("height held", (x) => Math.abs(x.lastVelNed?.[2] ?? 1) < 0.15, 30);
        const held = d?.heightM ?? 0;
        await sleep(3000);
        await read();
        expect(Math.abs((d?.heightM ?? 0) - held)).toBeLessThan(0.6);

        // The arrow keys fly it: forward more than 5 m from the pad.
        await holdUntil("ArrowUp", "6 m from the pad", (x) => distance(x.lastPosNed) >= 6, 60);
        expect(await hud("hud-speed")).toMatch(/^\d+\.\d m\/s$/);
        if (screenshot !== undefined) await p.screenshot({ path: screenshot });
        // The X-tail flaps (#35) are in every state message and the firmware moved them in flight.
        expect(d?.flapAngles).toHaveLength(4);
        note(`max flap deflection ${(((d?.maxFlapAngleRad ?? 0) * 180) / Math.PI).toFixed(1)} deg`);
        expect(d?.maxFlapAngleRad ?? 0).toBeGreaterThan(0.001);
        // C: the side view; D then A (yaw right, then left) held there turn it, and the firmware's
        // rudder mix deflects the flaps. The screenshot of the flaps is taken at the largest
        // deflection the page showed. Then the pilot's view from the ground for the next
        // screenshot, and back to the chase.
        const largestFlap = (x: DebugInfo) => Math.max(0, ...(x.flapAngles ?? []).map(Math.abs));
        const deg = (a: number) => ((a * 180) / Math.PI).toFixed(1);
        let shownFlapRad = 0;
        for (const next of ["side", "pilot"]) {
          await tap("KeyC");
          await waitFor(`${next} view`, (x) => x.camera === next, 5);
          if (next !== "side") continue;
          for (const key of ["KeyD", "KeyA"]) {
            await p.keyboard.down(key);
            try {
              const t0 = performance.now();
              while (performance.now() - t0 < 2000) {
                const now = await read();
                if (largestFlap(now) > shownFlapRad) {
                  shownFlapRad = largestFlap(now);
                  note(`flaps ${now.flapAngles?.map(deg).join(" ")} deg`);
                  if (screenshot !== undefined) {
                    await p.screenshot({ path: screenshot.replace(/\.png$/, "-flaps.png") });
                  }
                }
                await sleep(50);
              }
            } finally {
              await p.keyboard.up(key);
            }
          }
        }
        // The yaw stick moves the flaps by more than a degree (#35).
        expect(shownFlapRad).toBeGreaterThan((1 * Math.PI) / 180);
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

        // F: Fly like a plane (#37). It climbs to a safe height first, tips over and flies forward;
        // the page says so in plain words and the key list changes to the plane's controls.
        expect(await p.locator("#plane-button").isEnabled()).toBe(true);
        expect(await p.locator("#hover-button").isVisible()).toBe(false);
        await tap("KeyF");
        await waitFor("climbing for the plane", (x) => x.assistPhase === "ascending", 5);
        expect(await hud("hud-hint")).toBe("Climbing to a safe height first...");
        await waitFor("tipping over", (x) => x.assistPhase === "tipping", 180);
        expect(await hud("hud-hint")).toBe("Tipping over...");
        await waitFor("plane flight", (x) => x.assistPhase === "plane", 60);
        expect(d?.session?.mode).toBe("CRUISE");
        expect(await hud("hud-hint")).toBe(
          "Flying like a plane. Arrows steer, W/S speed up and slow down",
        );
        expect(await p.locator("#hover-button").isVisible()).toBe(true);
        expect(await p.locator("#plane-button").isVisible()).toBe(false);
        // (textContent: the key list sits in a closed <details>, which has no innerText.)
        expect(await p.locator("#beginner-mapping").textContent()).toMatch(/Steer left/);
        const planeStart = d?.lastPosNed;
        const sinceTipOver = (x: DebugInfo) =>
          planeStart === undefined || x.lastPosNed === undefined
            ? 0
            : Math.hypot(x.lastPosNed[0] - planeStart[0], x.lastPosNed[1] - planeStart[1]);
        await waitFor("30 m forward as a plane", (x) => sinceTipOver(x) >= 30, 120);
        const planeAirspeed = Math.hypot(...(d?.lastVelNed ?? [0, 0, 0]));
        note(`plane flight, ${planeAirspeed.toFixed(1)} m/s`);
        expect(planeAirspeed).toBeGreaterThan(10);
        // The chase camera keeps up: still the chase view, the page did not fail.
        expect(d?.camera).toBe("chase");
        await sleep(1000);
        if (screenshot !== undefined) {
          await p.screenshot({ path: screenshot.replace(/\.png$/, "-plane.png") });
        }
        // H: back to hover (QLOITER); the nose comes up and the assist says hovering again.
        await tap("KeyH");
        await waitFor("coming back", (x) => x.assistPhase === "returning", 5);
        expect(await hud("hud-hint")).toBe("Coming back to hover...");
        await waitFor("hovering again", (x) => x.assistPhase === "hovering", 60);
        expect(await p.locator("#plane-button").isVisible()).toBe(true);
        expect(await p.locator("#hover-button").isVisible()).toBe(false);

        // L lands gently (QLAND) and the motors stop: no crash from the controls themselves.
        await tap("KeyL");
        await waitFor("landing", (x) => x.assistPhase === "landing", 5);
        expect(await hud("hud-hint")).toBe("Landing...");
        await waitFor(
          "landed",
          (x) => (x.heightM ?? 1) < 0.05 && Math.abs(x.lastVelNed?.[2] ?? 1) < 0.05,
          300,
        );
        const landedAt = distance(d?.lastPosNed);
        await waitFor("disarmed", (x) => x.session?.armed === false, 60);
        await waitFor("idle again", (x) => x.assistPhase === "idle", 5);
        expect(await hud("hud-hint")).toBe("Landed. Press T to take off again.");
        expect(landedAt).toBeGreaterThanOrEqual(5);
        expect(maxHeightM).toBeGreaterThan(2.5);
        expect(crashed).toBe(false);

        // The advanced controls: today's key table, remembered; back to beginner again.
        await p.locator("#advanced-toggle").click();
        expect(await p.locator("#pilot-mapping tr").count()).toBeGreaterThanOrEqual(12);
        expect(await p.locator("#takeoff-button").isVisible()).toBe(false);
        await p.locator("#advanced-toggle").click();
        expect(await p.locator("#takeoff-button").isVisible()).toBe(true);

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
          // Two navigations race here (the form's own, and the page's one when the host closes the
          // socket with "logged out"): one of them may be aborted, so poll the URL.
          await p.click("#logout-button");
          for (let i = 0; i < 100 && p.url() !== `${url}login`; i++) await sleep(100);
          expect(p.url()).toBe(`${url}login`);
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

  // A phone (landscape, touch, coarse pointer) flies the same way with the Take off and Land
  // buttons and the right thumb stick (#32). Remote mode has the same page behind the login: the
  // flight above covers that; the phone run needs no second login.
  test.skipIf(passwordFile !== undefined)(
    "phone: Take off and Land buttons, a thumb stick moves it",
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
      const errors: string[] = [];
      let d: DebugInfo | undefined;
      let crashed = false;
      let maxHeightM = 0;
      const timeline: string[] = [];
      try {
        const context = await browser.newContext({
          viewport: { width: 740, height: 360 },
          hasTouch: true,
          isMobile: true,
          deviceScaleFactor: 2,
        });
        const p = await context.newPage();
        p.on("pageerror", (e) => errors.push(e.message));
        p.on("console", (m) => m.type() === "error" && errors.push(m.text()));
        await p.goto(url as string);
        let lastSignature = "";
        const read = async () => {
          d = (await p.evaluate("window.__droneSim")) as DebugInfo;
          if (d.session?.state === "crashed") crashed = true;
          const s = d.session;
          const signature = `${s?.armed}|${s?.mode}|${s?.ready_to_arm}|${s?.text}|${d.assistPhase}`;
          if (signature !== lastSignature) {
            lastSignature = signature;
            timeline.push(
              `${d.lastT?.toFixed(1)}s armed=${s?.armed} mode=${s?.mode} ready=${s?.ready_to_arm} phase=${d.assistPhase} throttle=${d.throttle?.toFixed(2)} text=${JSON.stringify(s?.text)}`,
            );
          }
          maxHeightM = Math.max(maxHeightM, d.heightM ?? 0);
          return d;
        };
        const waitFor = async (what: string, cond: (d: DebugInfo) => boolean, wallS: number) => {
          const t0 = performance.now();
          for (;;) {
            const now = await read();
            if (cond(now)) return;
            if (crashed) throw new Error(`crashed while waiting for: ${what}`);
            if (performance.now() - t0 > wallS * 1000) throw new Error(`timeout: ${what}`);
            await sleep(100);
          }
        };
        const hud = (id: string) => p.locator(`#${id}`).innerText();
        // Not "ready to arm": after the first test the firmware may sit in QLAND (no pilot, so a
        // failsafe), which is not armable until Take off selects the hover mode.
        await waitFor("flying", (x) => x.session?.state === "flying", 240);
        const start = d?.lastPosNed;
        const distance = (x: DebugInfo) =>
          start === undefined || x.lastPosNed === undefined
            ? 0
            : Math.hypot(x.lastPosNed[0] - start[0], x.lastPosNed[1] - start[1]);

        // The beginner layout: big Take off and Land buttons, no arm and mode buttons.
        expect(await p.evaluate("document.body.dataset.touch")).toBe("true");
        expect(d?.beginner).toBe(true);
        expect(await p.locator("#touch-buttons").isVisible()).toBe(false);
        expect(
          await p.locator("#touch-takeoff").isEnabled(),
          `Take off enabled; phase ${d?.assistPhase}, session ${JSON.stringify(d?.session)}`,
        ).toBe(true);
        expect(await p.locator("#touch-land").isEnabled()).toBe(false);
        for (const id of ["touch-takeoff", "touch-land"]) {
          const box = await p.locator(`#${id}`).boundingBox();
          expect(box?.height ?? 0).toBeGreaterThanOrEqual(48);
          expect(box?.width ?? 0).toBeGreaterThanOrEqual(48);
        }
        if (screenshot !== undefined) {
          await p.screenshot({ path: screenshot.replace(/\.png$/, "-phone-beginner.png") });
        }

        await p.locator("#touch-takeoff").tap();
        await waitFor("hovering", (x) => x.assistPhase === "hovering", 120);
        expect(d?.heightM ?? 0).toBeGreaterThanOrEqual(2.5);
        expect(await hud("hud-hint")).toBe("Hovering. Use the arrow keys to fly");

        // The right thumb: finger up by one stick radius is pitch forward, held until 6 m away.
        const cdp = await context.newCDPSession(p);
        const touch = (type: "touchStart" | "touchMove" | "touchEnd", y: number) =>
          cdp.send("Input.dispatchTouchEvent", {
            type,
            touchPoints: type === "touchEnd" ? [] : [{ x: 620, y, id: 1 }],
          });
        await touch("touchStart", 250);
        await touch("touchMove", 250 - 70);
        try {
          await waitFor("6 m from the pad", (x) => distance(x) >= 6, 90);
          if (screenshot !== undefined) {
            await p.screenshot({ path: screenshot.replace(/\.png$/, "-phone-flying.png") });
          }
        } finally {
          await touch("touchEnd", 0);
        }
        await waitFor(
          "stopped",
          (x) => Math.hypot(...((x.lastVelNed ?? [9, 9, 9]).slice(0, 2) as [number, number])) < 0.3,
          30,
        );

        // Fly like a plane with the button (#37): the page says so, the sticks are relabelled,
        // 30 m forward, then the Hover button.
        expect(await p.locator("#touch-plane").isEnabled()).toBe(true);
        expect(await p.locator("#touch-hover").isVisible()).toBe(false);
        await p.locator("#touch-plane").tap();
        await waitFor("plane flight", (x) => x.assistPhase === "plane", 240);
        expect(await hud("hud-hint")).toBe(
          "Flying like a plane. Arrows steer, W/S speed up and slow down",
        );
        expect(await p.locator("#touch-hover").isVisible()).toBe(true);
        expect(await p.locator("#touch-plane").isVisible()).toBe(false);
        expect(await p.locator("#touch-left-label").innerText()).toBe("SPEED");
        const planeStart = d?.lastPosNed;
        await waitFor(
          "30 m forward as a plane",
          (x) =>
            planeStart !== undefined &&
            x.lastPosNed !== undefined &&
            Math.hypot(x.lastPosNed[0] - planeStart[0], x.lastPosNed[1] - planeStart[1]) >= 30,
          120,
        );
        await sleep(1000);
        if (screenshot !== undefined) {
          await p.screenshot({ path: screenshot.replace(/\.png$/, "-phone-plane.png") });
        }
        await p.locator("#touch-hover").tap();
        await waitFor("hovering again", (x) => x.assistPhase === "hovering", 60);
        expect(await p.locator("#touch-plane").isVisible()).toBe(true);

        await p.locator("#touch-land").tap();
        await waitFor("landing", (x) => x.assistPhase === "landing", 5);
        await waitFor(
          "landed",
          (x) => (x.heightM ?? 1) < 0.05 && Math.abs(x.lastVelNed?.[2] ?? 1) < 0.05,
          300,
        );
        await waitFor("disarmed", (x) => x.session?.armed === false, 60);
        expect(maxHeightM).toBeGreaterThan(2.5);
        expect(crashed).toBe(false);
        expect(errors).toEqual([]);
      } finally {
        console.info(
          [
            `fly-e2e phone: max height ${maxHeightM.toFixed(2)} m, crashed: ${crashed}, last session: ${JSON.stringify(d?.session)}, errors: ${JSON.stringify(errors)}`,
            ...timeline.map((l) => `  ${l}`),
          ].join("\n"),
        );
        await browser.close();
      }
    },
  );
});
