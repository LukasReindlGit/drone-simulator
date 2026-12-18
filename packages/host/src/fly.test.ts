import { mkdtempSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import type {
  FirmwareInstance,
  FirmwareStatus,
  OutputMap,
  ParamSet,
} from "@drone-sim/firmware-ardupilot";
import { encodeMessage, type HostMessage, parseMessage } from "@drone-sim/protocol";
import { afterEach, describe, expect, test } from "vitest";
import WebSocket from "ws";
import { compileExampleAircraft, loadExampleAircraft } from "./example-aircraft.js";
import { FlyHost, STARTUP_LIMIT_S, StartupPacing } from "./fly.js";
import type { LogSink } from "./recorder.js";
import type { FirmwareLauncher } from "./session.js";
import { FakeLauncher } from "./test-helpers.js";

describe("StartupPacing", () => {
  test("free-run until the pre-arm checks pass, then real time for good", () => {
    const p = new StartupPacing();
    expect(p.mode(undefined, 0)).toBe("free-run");
    expect(p.mode({ armed: false, readyToArm: null }, 10)).toBe("free-run");
    expect(p.mode({ armed: false, readyToArm: false }, 40)).toBe("free-run");
    expect(p.mode({ armed: false, readyToArm: true }, 50)).toBe("real-time");
    // The checks fail again later (e.g. while armed): still real time.
    expect(p.mode({ armed: false, readyToArm: false }, 51)).toBe("real-time");
  });

  test("armed counts as ready, and the time limit ends the free-run anyway", () => {
    expect(new StartupPacing().mode({ armed: true, readyToArm: false }, 1)).toBe("real-time");
    const p = new StartupPacing();
    expect(p.mode(undefined, STARTUP_LIMIT_S - 0.001)).toBe("free-run");
    expect(p.mode(undefined, STARTUP_LIMIT_S)).toBe("real-time");
  });
});

const hosts: FlyHost[] = [];
const sockets: WebSocket[] = [];
afterEach(async () => {
  for (const s of sockets.splice(0)) s.terminate();
  for (const h of hosts.splice(0)) {
    h.end("stop");
    await h.done();
  }
});

function makeHost(status: () => FirmwareStatus | undefined, launcher = motorsOff()) {
  const { model } = compileExampleAircraft();
  const dir = mkdtempSync(join(tmpdir(), "fly-test-"));
  writeFileSync(join(dir, "index.html"), "<h1>fly</h1>");
  const host = new FlyHost({
    staticDir: dir,
    host: "127.0.0.1",
    port: 0,
    name: "x-wing-tailsitter",
    skeleton: loadExampleAircraft().skeleton,
    model,
    launcher,
    firmwareStatus: status,
    openLog: () => discard,
    statusIntervalMs: 10,
  });
  hosts.push(host);
  return host;
}

/**
 * A fake firmware that keeps the motors off: the aircraft stands on its pad. Each frame comes after
 * a turn of the event loop, as a UDP datagram does: `FakeFirmware` alone answers within the same
 * turn, and a free-run flight would then never let the timers and sockets run.
 */
class MotorsOff implements FirmwareLauncher {
  readonly inner = new FakeLauncher({ frameRateHz: 400, outputs: {} });
  get stopsDone(): number {
    return this.inner.stopsDone;
  }
  async launch(params: ParamSet, outputs: OutputMap): Promise<FirmwareInstance> {
    const instance = await this.inner.launch(params, outputs);
    const { link } = instance;
    return {
      ...instance,
      link: {
        nextFrame: async () => {
          await new Promise((r) => setImmediate(r));
          return link.nextFrame();
        },
        reply: (sensors, rc) => link.reply(sensors, rc),
        close: () => link.close(),
      },
    };
  }
}
const motorsOff = () => new MotorsOff();

/** Keeps nothing: a free-run flight writes a lot of log. */
const discard: LogSink = { write() {}, close: async () => {} };

async function connect(port: number) {
  const ws = new WebSocket(`ws://127.0.0.1:${port}/ws`);
  sockets.push(ws);
  const received: HostMessage[] = [];
  ws.on("message", (d) => received.push(parseMessage(d.toString("utf8")) as HostMessage));
  await new Promise<void>((resolve, reject) => {
    ws.once("open", () => resolve());
    ws.once("error", reject);
  });
  return { ws, received };
}

async function until(condition: () => boolean, ms = 5000): Promise<void> {
  const start = performance.now();
  while (!condition() && performance.now() - start < ms)
    await new Promise((r) => setTimeout(r, 10));
  expect(condition()).toBe(true);
}

const STATUS: FirmwareStatus = {
  connected: true,
  armed: false,
  mode: "QHOVER",
  texts: ["EKF3 IMU0 is using GPS"],
  armChanges: 0,
  readyToArm: false,
};

describe("FlyHost", () => {
  test("flies, reports the firmware's status, and goes real-time once it is ready", async () => {
    let status: FirmwareStatus = { ...STATUS };
    const host = makeHost(() => status);
    const { port } = await host.start();
    const { received } = await connect(port);
    await until(() => received.some((m) => m.type === "aircraft"));
    await until(() => received.some((m) => m.type === "session" && m.state === "flying"));
    await until(() => received.some((m) => m.type === "state"));
    const session = () => received.filter((m) => m.type === "session").at(-1);
    await until(() => session()?.type === "session" && session()?.ready_to_arm === false);
    expect(session()).toMatchObject({
      mode: "QHOVER",
      armed: false,
      text: "EKF3 IMU0 is using GPS",
    });
    // Not ready: free-run, faster than real time.
    await until(() => (host.session.realTimeFactor ?? 0) > 2);
    status = { ...STATUS, readyToArm: true };
    await until(() => session()?.type === "session" && session()?.ready_to_arm === true);
    // Ready: real time. The factor is measured over 1 s windows.
    await until(() => Math.abs((host.session.realTimeFactor ?? 0) - 1) < 0.2, 5000);
  });

  test("a reset from the browser ends the host with the flight stopped", async () => {
    const launcher = motorsOff();
    const host = makeHost(() => undefined, launcher);
    const { port } = await host.start();
    const { ws, received } = await connect(port);
    await until(() => received.some((m) => m.type === "session" && m.state === "flying"));
    ws.send(encodeMessage({ v: 1, type: "reset" }));
    hosts.splice(hosts.indexOf(host), 1);
    expect(await host.done()).toBe("reset");
    expect(host.session.state.kind).toBe("idle");
    expect(launcher.stopsDone).toBe(1);
    expect(host.gateway.clients).toBe(0);
  });
});
