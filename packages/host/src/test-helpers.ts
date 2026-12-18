// Shared by the tests of this package. Not part of the package API.
import {
  FakeFirmware,
  type FakeFirmwareOptions,
  type FirmwareExit,
  type FirmwareFrame,
  type FirmwareInstance,
  type FirmwareLink,
  LinkClosedError,
  type LinkEvent,
  type OutputMap,
  type ParamSet,
} from "@drone-sim/firmware-ardupilot";
import { NEUTRAL_PILOT, type PilotInput } from "@drone-sim/protocol";
import type { Page } from "playwright-core";
import type { Clock } from "./pacing.js";

/**
 * Waits until a JavaScript expression is truthy in the page, polling every 50 ms. Playwright's
 * `waitForFunction` with a string evaluates it inside the page, which the page's
 * Content-Security-Policy forbids (no 'unsafe-eval', #28); `page.evaluate` goes through the
 * DevTools protocol, which the CSP does not cover.
 */
export async function waitForPage(
  page: Page,
  expression: string,
  timeoutMs: number,
): Promise<void> {
  const until = Date.now() + timeoutMs;
  for (;;) {
    if (await page.evaluate(expression)) return;
    if (Date.now() > until) throw new Error(`timeout after ${timeoutMs} ms: ${expression}`);
    await new Promise((r) => setTimeout(r, 50));
  }
}

import type { PilotSource } from "./pilot.js";
import type { FirmwareLauncher } from "./session.js";

/** A wall clock that only moves when told to, or by the waits it is asked for. */
export class FakeClock implements Clock {
  t = 0;
  readonly sleeps: number[] = [];
  nowMs(): number {
    return this.t;
  }
  async sleep(ms: number): Promise<void> {
    this.sleeps.push(ms);
    this.t += ms;
  }
}

/** The same pilot input at every frame. */
export class ConstantPilot implements PilotSource {
  constructor(private readonly input: PilotInput = NEUTRAL_PILOT) {}
  latest(): PilotInput {
    return this.input;
  }
}

export interface FakeLauncherOptions extends FakeFirmwareOptions {
  /** `launch()` throws this message: the firmware did not start. */
  failLaunch?: string;
  /**
   * The process ends after this many `nextFrame()` calls; the link then waits forever, as a real
   * link does for a dead SITL until its timeout.
   */
  exitAfterCalls?: number;
  /** The link never answers (until closed): a firmware that hangs. */
  hang?: boolean;
  /** `waitedMs` reported with each timeout event. Default 2000, the real link's timeout. */
  timeoutWaitMs?: number;
  /** `launch()` takes this long, wall-clock ms (a slow container start). */
  launchDelayMs?: number;
  /** `stop()` takes this long, wall-clock ms (a container that is slow to stop). */
  stopDelayMs?: number;
}

const delay = (ms: number | undefined) =>
  ms === undefined ? Promise.resolve() : new Promise((r) => setTimeout(r, ms));

/** Starts a `FakeFirmware` as the firmware, with a fake process around it. */
export class FakeLauncher implements FirmwareLauncher {
  readonly launches: { params: ParamSet; outputs: OutputMap }[] = [];
  /** The fake of the last launch: its replies. */
  firmware: FakeFirmware | undefined;
  stops = 0;
  /** Stops that have finished. */
  stopsDone = 0;

  constructor(private readonly o: FakeLauncherOptions) {}

  async launch(params: ParamSet, outputs: OutputMap): Promise<FirmwareInstance> {
    this.launches.push({ params, outputs });
    await delay(this.o.launchDelayMs);
    if (this.o.failLaunch !== undefined) throw new Error(this.o.failLaunch);
    const fake = new FakeFirmware(this.o);
    this.firmware = fake;
    let exit: (e: FirmwareExit) => void = () => {};
    const exited = new Promise<FirmwareExit>((r) => {
      exit = r;
    });
    const hung: ((e: Error) => void)[] = [];
    const hangForever = () =>
      new Promise<FirmwareFrame | LinkEvent>((_, reject) => {
        hung.push(reject);
      });
    let calls = 0;
    const o = this.o;
    const link: FirmwareLink = {
      async nextFrame() {
        if (o.hang === true) return hangForever();
        if (o.exitAfterCalls !== undefined && calls >= o.exitAfterCalls) {
          exit({ code: 137, signal: null, detail: "killed (fake)" });
          return hangForever();
        }
        calls++;
        const x = await fake.nextFrame();
        return x.kind === "timeout" ? { kind: "timeout", waitedMs: o.timeoutWaitMs ?? 2000 } : x;
      },
      reply: (sensors, rc) => fake.reply(sensors, rc),
      async close() {
        for (const reject of hung) reject(new LinkClosedError());
        await fake.close();
      },
    };
    return {
      link,
      exited,
      stop: async () => {
        this.stops++;
        await delay(this.o.stopDelayMs);
        exit({ code: null, signal: "SIGTERM", detail: "stopped (fake)" });
        await link.close();
        this.stopsDone++;
      },
    };
  }
}
