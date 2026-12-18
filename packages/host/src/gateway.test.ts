import { mkdirSync, mkdtempSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import type { FirmwareFrame } from "@drone-sim/firmware-ardupilot";
import type { TruthState } from "@drone-sim/physics";
import {
  encodeMessage,
  type HostMessage,
  NEUTRAL_PILOT,
  type PilotMessage,
  parseMessage,
} from "@drone-sim/protocol";
import { afterEach, beforeEach, describe, expect, test } from "vitest";
import WebSocket from "ws";
import { compileExampleAircraft, loadExampleAircraft } from "./example-aircraft.js";
import {
  describeAircraft,
  Gateway,
  type GatewayOptions,
  sessionMessage,
  stateMessage,
} from "./gateway.js";
import { XWING_TAILSITTER } from "./xwing-tailsitter.js";

const truthAt = (timeS: number): TruthState => ({
  timeS,
  positionNed: [1, 2, -3],
  velocityNed: [0, 0, 0],
  accelerationNed: [0, 0, 0],
  attitudeNedFrd: [1, 0, 0, 0],
  angularRateFrd: [0, 0, 0],
  battery: { voltageV: 16, currentA: 0, consumedAh: 0, stateOfCharge: 1 } as TruthState["battery"],
});
const frame = (actuators: Record<string, number>): FirmwareFrame => ({
  kind: "frame",
  frameCount: 0,
  frameRateHz: 400,
  dtS: 1 / 400,
  missedFrames: 0,
  actuators,
  raw: [],
});

let dir: string;
let gateway: Gateway | undefined;
const sockets: WebSocket[] = [];

beforeEach(() => {
  dir = mkdtempSync(join(tmpdir(), "gateway-test-"));
  writeFileSync(join(dir, "index.html"), "<h1>hello</h1>");
  mkdirSync(join(dir, "assets"));
  writeFileSync(join(dir, "assets", "app.js"), "export {};");
});

afterEach(async () => {
  for (const s of sockets.splice(0)) s.terminate();
  await gateway?.close();
  gateway = undefined;
});

async function start(options: Partial<GatewayOptions> = {}) {
  gateway = new Gateway({ staticDir: dir, ...options });
  return { gateway, ...(await gateway.start()) };
}

/** Connects and collects messages. `waitFor(n)` resolves when n have arrived. */
async function connect(url: string) {
  const ws = new WebSocket(`${url.replace("http", "ws")}ws`);
  sockets.push(ws);
  const received: HostMessage[] = [];
  const waiters: (() => void)[] = [];
  ws.on("message", (data) => {
    received.push(parseMessage(data.toString("utf8")) as HostMessage);
    for (const w of waiters.splice(0)) w();
  });
  await new Promise<void>((resolve, reject) => {
    ws.once("open", () => resolve());
    ws.once("error", reject);
  });
  const waitFor = async (n: number) => {
    while (received.length < n) await new Promise<void>((r) => waiters.push(r));
  };
  return { ws, received, waitFor };
}

const pilotMessage = (seq: number, throttle: number): string =>
  encodeMessage({
    v: 1,
    type: "pilot",
    seq,
    roll: 0,
    pitch: 0,
    yaw: 0,
    throttle,
    buttons: { arm: true, mode: 1 },
  } satisfies PilotMessage);

async function until(condition: () => boolean): Promise<void> {
  for (let i = 0; i < 200 && !condition(); i++) await new Promise((r) => setTimeout(r, 10));
  expect(condition()).toBe(true);
}

describe("Gateway: static files", () => {
  test("serves the web app and its assets with content types", async () => {
    const { url } = await start();
    const index = await fetch(url);
    expect(index.status).toBe(200);
    expect(index.headers.get("content-type")).toContain("text/html");
    expect(await index.text()).toBe("<h1>hello</h1>");
    const js = await fetch(`${url}assets/app.js`);
    expect(js.headers.get("content-type")).toContain("text/javascript");
  });

  test("404 for a missing file, and nothing outside the directory", async () => {
    const { url, port } = await start();
    expect((await fetch(`${url}missing.js`)).status).toBe(404);
    // fetch normalises "..": send the raw request line instead.
    const { request } = await import("node:http");
    const status = await new Promise<number>((resolve, reject) => {
      const req = request({ host: "127.0.0.1", port, path: "/%2e%2e/%2e%2e/etc/passwd" }, (res) => {
        res.resume();
        resolve(res.statusCode ?? 0);
      });
      req.on("error", reject);
      req.end();
    });
    expect([403, 404]).toContain(status);
  });
});

describe("Gateway: protocol v1", () => {
  test("a browser that connects first gets the aircraft, then the session", async () => {
    const { gateway, url } = await start();
    const compiled = compileExampleAircraft();
    const info = describeAircraft("x-wing", expectSkeleton(), compiled.model);
    gateway.setAircraft(info);
    const { received, waitFor } = await connect(url);
    await waitFor(2);
    expect(received[0]).toMatchObject({ type: "aircraft", name: "x-wing" });
    expect(received[1]).toEqual({ v: 1, type: "session", state: "idle", armed: null, mode: null });
  });

  test("sends state snapshots about 60 Hz of simulation time, with motors in aircraft order", async () => {
    const { gateway, url } = await start({ realTimeFactor: () => 0.5 });
    gateway.setAircraft(describeAircraft("x", expectSkeleton(), compileExampleAircraft().model));
    const { received, waitFor } = await connect(url);
    await waitFor(2);
    // One second at 400 Hz: 400 frames, 60 snapshots (+1 for the first).
    for (let i = 0; i <= 400; i++) {
      gateway.onFrame(
        truthAt(i / 400),
        frame({ motor1: 0.1, motor2: 0.2, motor3: 0.3, motor4: 0.4 }),
      );
    }
    await until(() => received.filter((m) => m.type === "state").length >= 57);
    const states = received.filter((m) => m.type === "state");
    // Every 7th frame (7/400 = 17.5 ms ≥ 1/60 s): 58 snapshots over the second.
    expect(states.length).toBe(58);
    expect(states[0]).toMatchObject({
      t: 0,
      pos_ned: [1, 2, -3],
      motors: [0.1, 0.2, 0.3, 0.4],
      rtf: 0.5,
    });
  });

  test("snapshots start over when the simulation clock does (a firmware restart)", async () => {
    const { gateway, url } = await start();
    const { received } = await connect(url);
    gateway.onFrame(truthAt(5), frame({}));
    gateway.onFrame(truthAt(0.0025), frame({}));
    await until(() => received.filter((m) => m.type === "state").length === 2);
  });

  test("session changes and the firmware's armed state and mode are broadcast", async () => {
    const { gateway, url } = await start();
    const { received, waitFor } = await connect(url);
    await waitFor(1);
    gateway.onState({ kind: "flying" });
    gateway.setFirmwareStatus({ armed: true, mode: "QHOVER" });
    gateway.setFirmwareStatus({ armed: true, mode: "QHOVER" }); // unchanged: not sent again
    gateway.onState({
      kind: "failed",
      failure: { kind: "sitl_exited", message: "SITL exited with code 137" },
    });
    await waitFor(4);
    expect(received.slice(1)).toEqual([
      { v: 1, type: "session", state: "flying", armed: null, mode: null },
      { v: 1, type: "session", state: "flying", armed: true, mode: "QHOVER" },
      {
        v: 1,
        type: "session",
        state: "failed",
        detail: "sitl_exited: SITL exited with code 137",
        armed: true,
        mode: "QHOVER",
      },
    ]);
  });

  test("keeps the latest pilot input and drops a stale or invalid message", async () => {
    const errors: string[] = [];
    const { gateway, url } = await start({ onProtocolError: (e) => errors.push(e.message) });
    expect(gateway.pilotSource.latest(0)).toEqual(NEUTRAL_PILOT);
    const { ws } = await connect(url);
    ws.send(pilotMessage(1, 0.2));
    ws.send(pilotMessage(3, 0.6));
    ws.send(pilotMessage(2, 0.9)); // reordered: older than 3
    ws.send("nonsense");
    ws.send(encodeMessage({ v: 1, type: "session", state: "idle", armed: null, mode: null }));
    await until(() => errors.length === 2);
    expect(gateway.pilotSource.latest(0)).toEqual({
      roll: 0,
      pitch: 0,
      yaw: 0,
      throttle: 0.6,
      buttons: { arm: true, mode: 1 },
    });
    expect(gateway.pilotSeq).toBe(3);
    expect(errors[0]).toBe("not JSON");
    expect(errors[1]).toContain('may not send "session"');
  });

  test("a reset message reaches onReset; without onReset it is a protocol error", async () => {
    let resets = 0;
    const { url } = await start({ onReset: () => resets++ });
    const { ws } = await connect(url);
    ws.send(encodeMessage({ v: 1, type: "reset" }));
    await until(() => resets === 1);
    await gateway?.close();
    const errors: string[] = [];
    const second = await start({ onProtocolError: (e) => errors.push(e.message) });
    const other = await connect(second.url);
    other.ws.send(encodeMessage({ v: 1, type: "reset" }));
    await until(() => errors.length === 1);
    expect(errors[0]).toContain('may not send "reset"');
  });

  test("readiness to arm and the firmware's text go out with the session", async () => {
    const { gateway, url } = await start();
    const { received, waitFor } = await connect(url);
    await waitFor(1);
    gateway.setFirmwareStatus({ armed: false, mode: "QHOVER", readyToArm: false, text: "a" });
    gateway.setFirmwareStatus({ armed: false, mode: "QHOVER", readyToArm: true, text: "a" });
    gateway.setFirmwareStatus({ armed: false, mode: "QHOVER", readyToArm: true, text: "a" });
    gateway.setFirmwareStatus({ armed: false, mode: "QHOVER", readyToArm: true, text: "b" });
    await waitFor(4);
    await new Promise((r) => setTimeout(r, 50));
    expect(received.slice(1).map((m) => m.type === "session" && [m.ready_to_arm, m.text])).toEqual([
      [false, "a"],
      [true, "a"],
      [true, "b"],
    ]);
  });

  test("no pilot message for 0.5 s: the last input comes back with failsafe set", async () => {
    let nowMs = 1000;
    const { gateway, url } = await start({ now: () => nowMs });
    // No browser has spoken yet: neutral, not a lost link.
    nowMs += 10_000;
    expect(gateway.pilotSource.latest(0)).toEqual(NEUTRAL_PILOT);
    const { ws } = await connect(url);
    ws.send(pilotMessage(1, 0.6));
    await until(() => gateway.pilotSeq === 1);
    nowMs += 499;
    expect(gateway.pilotSource.latest(0).failsafe).toBeUndefined();
    nowMs += 1;
    expect(gateway.pilotSource.latest(0)).toEqual({
      roll: 0,
      pitch: 0,
      yaw: 0,
      throttle: 0.6,
      buttons: { arm: true, mode: 1 },
      failsafe: true,
    });
    // The browser comes back: flying again.
    ws.send(pilotMessage(2, 0.7));
    await until(() => gateway.pilotSeq === 2);
    expect(gateway.pilotSource.latest(0).failsafe).toBeUndefined();
    expect(gateway.pilotSource.latest(0).throttle).toBe(0.7);
  });

  test("a disconnected browser goes to failsafe after 0.5 s", async () => {
    let nowMs = 0;
    const { gateway, url } = await start({ now: () => nowMs });
    const { ws } = await connect(url);
    ws.send(pilotMessage(1, 0.5));
    await until(() => gateway.pilotSeq === 1);
    ws.close();
    await until(() => gateway.clients === 0);
    nowMs += 600;
    expect(gateway.pilotSource.latest(0).failsafe).toBe(true);
  });
});

describe("messages from the session", () => {
  test("sessionMessage names a crash's reason", () => {
    const crash = {
      timeS: 3,
      contactIndex: 0,
      contactKind: "gear" as const,
      impactSpeedMps: 4,
      attitudeNedFrd: [1, 0, 0, 0] as const,
      reason: "gear hit the ground at 4.0 m/s",
    };
    const m = sessionMessage(
      { kind: "crashed", crash: crash as never },
      { armed: true, mode: null },
    );
    expect(m).toMatchObject({ state: "crashed", detail: "gear hit the ground at 4.0 m/s" });
  });

  test("describeAircraft lists the four wings and motors of the X-wing from its skeleton", () => {
    const { message, motorActuators } = describeAircraft(
      "x-wing",
      loadExampleAircraft("x-wing-tailsitter").skeleton,
      XWING_TAILSITTER,
    );
    expect(message.wings).toHaveLength(4);
    expect(message.motors).toHaveLength(4);
    expect(motorActuators).toEqual(["motor1", "motor2", "motor3", "motor4"]);
    expect(message.cg).toEqual([...XWING_TAILSITTER.cgBody]);
    expect(message).not.toHaveProperty("fuselage");
    expect(message).not.toHaveProperty("flaps");
  });

  test("describeAircraft carries the double-X tailsitter's fuselage, eight wings and four flaps", () => {
    const skeleton = expectSkeleton();
    const { message, motorActuators } = describeAircraft(
      "x-tail-tailsitter",
      skeleton,
      compileExampleAircraft().model,
    );
    expect(message.wings).toHaveLength(8);
    expect(motorActuators).toEqual(["motor1", "motor2", "motor3", "motor4"]);
    expect(message.fuselage).toEqual({ nose: [0, 0, 0], tail: [-0.45, 0, 0], diameter: 0.12 });
    expect(message.flaps?.map((f) => f.wing)).toEqual(["tail_1", "tail_2", "tail_3", "tail_4"]);
    expect(message.flaps?.[0]?.tip_te).toEqual(skeleton.flaps?.[0]?.tipTrailingEdge);
    // The F2004's 4" propeller: 4 × 0.0254 m.
    expect(message.motors.map((m) => m.prop_diameter)).toEqual([0.1016, 0.1016, 0.1016, 0.1016]);
  });

  test("the example's flaps have servos; the state message carries their commands and angles (#35)", () => {
    const { flaps } = describeAircraft(
      "x-tail-tailsitter",
      expectSkeleton(),
      compileExampleAircraft().model,
    );
    expect(flaps).toEqual([
      { actuator: "flap1", modelIndex: 0 },
      { actuator: "flap2", modelIndex: 1 },
      { actuator: "flap3", modelIndex: 2 },
      { actuator: "flap4", modelIndex: 3 },
    ]);
    const truth = { ...truthAt(1), flapDeflectionsRad: [0.1, -0.2, 0, 0.3] };
    const m = stateMessage(truth, [], 1, [
      { command: 0.5, modelIndex: 0 },
      { command: -1, modelIndex: 1 },
      { command: 0, modelIndex: -1 },
      { command: 1, modelIndex: 3 },
    ]);
    expect(m.flap_commands).toEqual([0.5, -1, 0, 1]);
    // A flap without a servo stays at neutral.
    expect(m.flap_angles).toEqual([0.1, -0.2, 0, 0.3]);
    expect(stateMessage(truthAt(1), [], 1).flap_angles).toBeUndefined();
  });

  test("stateMessage carries the CG velocity", () => {
    const m = stateMessage({ ...truthAt(1), velocityNed: [3, -4, 0.5] }, [], 1);
    expect(m.vel_ned).toEqual([3, -4, 0.5]);
  });

  test("stateMessage rejects nothing itself, but a NaN cannot be encoded", () => {
    const m = stateMessage(truthAt(Number.NaN), [], undefined);
    expect(() => encodeMessage(m)).toThrow(/non-finite/);
  });
});

const expectSkeleton = () => loadExampleAircraft().skeleton;
