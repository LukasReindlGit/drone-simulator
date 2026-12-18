// A mocked gamepad flies the example tailsitter on ArduPlane SITL through the real web app
// (headless Chromium), the gateway and the session (#11): arm, take off, hover, switch the flight
// mode on a button, then the pilot link is lost and ArduPilot's own failsafe decides what happens.
//
// The page is the real one; only `navigator.getGamepads()` is replaced (a gamepad needs a human
// and a device). A scripted pilot (`HoverScript`) decides the sticks; the test turns them into
// the gamepad's axes and buttons, the page maps them back and sends them over the WebSocket.
//
// Skipped unless SITL_GAMEPAD=1. scripts/sitl-gamepad.sh starts SITL (the copter-tailsitter
// parameter file), builds the web app and runs this file in the browser image inside SITL's
// network namespace, once per link-loss case:
//   SITL_GAMEPAD_CASE=gamepad-hover   the gamepad is unplugged while hovering in QHOVER
//   SITL_GAMEPAD_CASE=browser-loiter  QLOITER selected on a button, then the browser is closed
import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import {
  ArduPilotJsonLink,
  COPTER_TAILSITTER,
  type FirmwareExit,
  type FirmwareInstance,
  formatParamFile,
  MavlinkStatusClient,
  type OutputMap,
  type ParamSet,
} from "@drone-sim/firmware-ardupilot";
import type { TruthState } from "@drone-sim/physics";
import { chromium } from "playwright-core";
import { describe, expect, test } from "vitest";
import {
  compileBakedExample,
  loadExampleAircraft,
  tailsitterRestHeightM,
  tailsitterSpawn,
} from "./example-aircraft.js";
import { describeAircraft, Gateway } from "./gateway.js";
import { HoverScript } from "./pilot.js";
import { MemoryLogSink } from "./recorder.js";
import { type FirmwareLauncher, Session } from "./session.js";
import { waitForPage } from "./test-helpers.js";

const PARAM_FILE = new URL("../../../docker/sitl/params/copter-tailsitter.parm", import.meta.url);
const SITE = fileURLToPath(new URL("../../web/site", import.meta.url));

/** SITL started by the script: the JSON link on 127.0.0.1:9002, MAVLink on 127.0.0.1:5760. */
class ScriptStartedSitl implements FirmwareLauncher {
  mav: MavlinkStatusClient | undefined;

  async launch(params: ParamSet, outputs: OutputMap): Promise<FirmwareInstance> {
    expect(readFileSync(PARAM_FILE, "utf8").endsWith(formatParamFile(params))).toBe(true);
    const link = await ArduPilotJsonLink.open({
      address: "127.0.0.1",
      outputMap: outputs,
      timeoutMs: 5000,
    });
    const mav = await MavlinkStatusClient.connect("127.0.0.1", 5760);
    this.mav = mav;
    const exited = mav.closed.then(
      ({ byUs }): FirmwareExit => ({
        code: null,
        signal: null,
        detail: byUs ? "stopped by the session" : "SITL closed its MAVLink connection",
      }),
    );
    return {
      link,
      exited,
      async stop() {
        mav.close();
        await link.close();
      },
    };
  }
}

/** Standard gamepad layout buttons (the page's `BUTTON`), and the dead zone it applies. */
const START = 9;
const BACK = 8;
const BUTTON_Y = 3;
const DEADZONE = 0.1;

/** A stick value that comes out of the page's dead zone mapping as `x` (the inverse). */
const rawStick = (x: number): number =>
  x === 0 ? 0 : Math.sign(x) * (Math.abs(x) * 0.9 + DEADZONE);

interface MockPad {
  mapping: "standard";
  connected: boolean;
  axes: number[];
  buttons: { pressed: boolean }[];
}

const SPINNING = 0.05;
/** Give up on the whole flight after this many seconds of simulation time. */
const LIMIT_S = 240;
const CASE = process.env.SITL_GAMEPAD_CASE ?? "gamepad-hover";

describe.skipIf(process.env.SITL_GAMEPAD !== "1" || process.env.DRONE_SIM_CHROMIUM === undefined)(
  "gamepad in the browser on ArduPlane SITL",
  () => {
    test(`${CASE}: arm, take off, hover, mode button, lose the pilot link, firmware failsafe`, async () => {
      const loaded = loadExampleAircraft();
      // With its aero bake (scripts/sitl-gamepad.sh bakes first): the parameter file is written for it.
      const { model } = compileBakedExample();
      const rest = tailsitterRestHeightM(model);
      const heightOf = (t: TruthState) => -t.positionNed[2] - rest;
      const launcher = new ScriptStartedSitl();
      let truth: TruthState | undefined;
      let motors: number[] = [];
      let session: Session | undefined;
      let crashed = false;
      const gateway = new Gateway({
        staticDir: SITE,
        realTimeFactor: () => session?.realTimeFactor,
      });
      const pilot = new HoverScript({
        heightM: () => (truth === undefined ? 0 : heightOf(truth)),
        armAtS: 60,
        propsSpinning: () => motors.length > 0 && Math.min(...motors) >= SPINNING,
        hoverS: 1000,
      });
      session = new Session({
        profile: COPTER_TAILSITTER,
        launcher,
        pacing: "real-time",
        openLog: () => new MemoryLogSink(),
        onState: (state) => {
          gateway.onState(state);
          if (state.kind === "crashed") crashed = true;
        },
        onFrame: (t, f) => {
          truth = t;
          // The motors only: the flaps' commands (#35) are -1..1 around neutral.
          motors = model.rotors.map((r) => f.actuators[r.actuatorId] ?? 0);
          gateway.onFrame(t, f);
          if (t.timeS > LIMIT_S) session?.stop();
        },
      });
      gateway.setAircraft(describeAircraft(loaded.aircraft.name, loaded.skeleton, model));
      const { url } = await gateway.start();
      const statusTimer = setInterval(() => {
        const s = launcher.mav?.status;
        if (s !== undefined) gateway.setFirmwareStatus({ armed: s.armed, mode: s.mode });
      }, 100);

      const browser = await chromium.launch({
        executablePath: process.env.DRONE_SIM_CHROMIUM as string,
        args: [
          "--no-sandbox",
          "--disable-dev-shm-usage",
          "--use-gl=angle",
          "--use-angle=swiftshader",
          "--enable-unsafe-swiftshader",
        ],
      });
      const page = await browser.newPage({ viewport: { width: 640, height: 400 } });
      const errors: string[] = [];
      page.on("pageerror", (e) => errors.push(e.message));
      // The mocked gamepad: the test sets `window.__pad`, the page polls it like the real API.
      await page.addInitScript(
        "window.__pad = null; navigator.getGamepads = () => [window.__pad];",
      );

      const pad: MockPad = {
        mapping: "standard",
        connected: true,
        axes: [0, 0, 0, 0],
        buttons: Array.from({ length: 17 }, () => ({ pressed: false })),
      };
      const setPad = (): Promise<unknown> => page.evaluate(`window.__pad = ${JSON.stringify(pad)}`);
      /** Holds a button for 100 ms of wall-clock time, so the page sees the press. */
      const press = async (button: number): Promise<void> => {
        (pad.buttons[button] as { pressed: boolean }).pressed = true;
        await setPad();
        await new Promise((r) => setTimeout(r, 100));
        (pad.buttons[button] as { pressed: boolean }).pressed = false;
        await setPad();
      };

      const log: string[] = [];
      const note = (text: string) => log.push(`${truth?.timeS.toFixed(1)}s ${text}`);
      const hud = (id: string) => page.locator(`#${id}`).innerText();

      let session_: Promise<unknown> | undefined;
      let linkLostAtS: number | undefined;
      let linkLostHeightM = 0;
      let modeAfterLoss: string | undefined;
      let modeSwitchedToLoiter = false;
      let hudModeAfterY: string | undefined;
      let landedAtS: number | undefined;
      let maxHeight = 0;
      let armedPrev = false;
      let stopRequested = false;

      try {
        session_ = session.fly({
          model,
          spawn: tailsitterSpawn(model),
          pilot: gateway.pilotSource,
        });
        const flight = session_;
        await page.goto(url);
        await waitForPage(page, "window.__droneSim.statesReceived > 0", 60_000);

        // The driver: every 30 ms of wall-clock time, the script's sticks become gamepad axes.
        let busy = false;
        const driver = setInterval(() => {
          if (busy || truth === undefined || linkLostAtS !== undefined) return;
          busy = true;
          void (async () => {
            try {
              const t = truth as TruthState;
              const input = pilot.latest(t.timeS);
              maxHeight = Math.max(maxHeight, heightOf(t));
              pad.axes = [
                rawStick(input.yaw),
                -rawStick(2 * input.throttle - 1),
                rawStick(input.roll),
                rawStick(input.pitch),
              ];
              await setPad();
              if (input.buttons.arm !== armedPrev) {
                armedPrev = input.buttons.arm;
                note(`arm switch ${armedPrev ? "up" : "down"}`);
                await press(armedPrev ? START : BACK);
              }
            } catch {
              // The browser went away under the driver: that is the case under test.
            } finally {
              busy = false;
            }
          })();
        }, 30);

        const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));
        const waitFor = async (what: string, cond: () => boolean, wallS: number) => {
          const start = performance.now();
          while (!cond()) {
            if (performance.now() - start > wallS * 1000) throw new Error(`timeout: ${what}`);
            await sleep(100);
          }
          note(what);
        };
        const mav = (): { armed: boolean; mode: string } => {
          const s = launcher.mav?.status;
          return { armed: s?.armed ?? false, mode: s?.mode ?? "unknown" };
        };

        // Take off with the script, hover for a while.
        await waitFor("props spinning after the arm switch", () => pilot.phase === "climb", 200);
        await waitFor("hovering", () => pilot.phase === "hover", 120);
        expect(mav().armed).toBe(true);
        expect(mav().mode).toBe("QHOVER");
        await waitFor(
          "hover held for 4 s",
          () => truth !== undefined && truth.timeS - (pilot.phaseStartS.hover ?? 1e9) >= 4,
          60,
        );
        const hoverHeight = heightOf(truth as TruthState);
        expect(hoverHeight).toBeGreaterThan(2.5);
        expect(hoverHeight).toBeLessThan(3.5);

        if (CASE === "browser-loiter") {
          // The mode button: Y selects QLOITER, the firmware reports it and the HUD shows it.
          await press(BUTTON_Y);
          await waitFor("firmware in QLOITER", () => mav().mode === "QLOITER", 30);
          modeSwitchedToLoiter = true;
          await waitForPage(
            page,
            "document.getElementById('hud-mode').textContent === 'QLOITER'",
            10_000,
          );
          hudModeAfterY = await hud("hud-mode");
          await sleep(1500);
        }

        // The pilot input is arriving as sent: the host has the arm switch up, no failsafe.
        const live = gateway.pilotSource.latest(0);
        expect(live.buttons.arm).toBe(true);
        expect(live.failsafe).toBeUndefined();

        // Lose the pilot link.
        linkLostAtS = (truth as TruthState).timeS;
        linkLostHeightM = heightOf(truth as TruthState);
        const modeBefore = mav().mode;
        note(`link lost in ${modeBefore} at ${linkLostHeightM.toFixed(2)} m`);
        if (CASE === "gamepad-hover") {
          pad.connected = false;
          await setPad();
        } else {
          await browser.close();
        }
        // Within 0.5 s of wall-clock time the host has the failsafe on.
        await waitFor("host in failsafe", () => gateway.pilotSource.latest(0).failsafe === true, 3);

        // ArduPilot reacts: it leaves the hover mode by itself.
        await waitFor("firmware left the hover mode", () => mav().mode !== modeBefore, 30);
        modeAfterLoss = mav().mode;
        // And lands the aircraft (QLAND descends, then disarms on the ground).
        await waitFor(
          "landed",
          () =>
            truth !== undefined && heightOf(truth) < 0.05 && truth.timeS > (linkLostAtS ?? 0) + 2,
          120,
        );
        landedAtS = (truth as TruthState).timeS;
        await waitFor("disarmed by the firmware", () => !mav().armed, 60);

        stopRequested = true;
        clearInterval(driver);
        session.stop();
        await flight;
      } finally {
        clearInterval(statusTimer);
        if (!stopRequested) session.stop();
        if (session_ !== undefined) await session_.catch(() => undefined);
        await browser.close().catch(() => undefined);
        await gateway.close();
        console.info(
          [
            `gamepad-sitl (${CASE}):`,
            ...log.map((l) => `  ${l}`),
            `  link lost at ${linkLostAtS?.toFixed(1)} s at ${linkLostHeightM.toFixed(2)} m, firmware mode after: ${modeAfterLoss}`,
            `  landed at ${landedAtS?.toFixed(1)} s, max height ${maxHeight.toFixed(2)} m`,
            `  QLOITER on button: ${modeSwitchedToLoiter}, HUD showed ${hudModeAfterY}`,
            `  page errors: ${JSON.stringify(errors)}`,
            `  status texts: ${launcher.mav?.status.texts.join(" / ")}`,
          ].join("\n"),
        );
      }

      expect(errors).toEqual([]);
      expect(linkLostAtS).toBeDefined();
      expect(modeAfterLoss).toMatch(/^Q(LAND|RTL)$/);
      expect(landedAtS).toBeDefined();
      expect(crashed).toBe(false);
      if (CASE === "browser-loiter") expect(modeSwitchedToLoiter).toBe(true);
    }, 900_000);
  },
);
