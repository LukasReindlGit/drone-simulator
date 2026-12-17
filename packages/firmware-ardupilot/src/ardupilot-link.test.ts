// FirmwareLink against a fake SITL: real recorded servo packets (fixtures/servo-packets.json),
// delivered through an in-memory transport, with replies checked byte for byte.
import { describe, expect, test } from "vitest";
import { ArduPilotJsonLink, classifyFrame } from "./ardupilot-link.js";
import { encodeReply } from "./json-reply.js";
import {
  type FirmwareFrame,
  LinkClosedError,
  type LinkEvent,
  NonFiniteValueError,
} from "./link.js";
import type { OutputMap } from "./outputs.js";
import { MemoryTransport, recorded, recordedPackets, restSensors } from "./test-helpers.js";
import { openUdpTransport } from "./transport.js";

const MAP: OutputMap = [
  { channel: 3, actuator: "throttle", kind: "motor", pwmMinUs: 1000, pwmMaxUs: 2000 },
  { channel: 5, actuator: "motor1", kind: "motor", pwmMinUs: 1000, pwmMaxUs: 2000 },
];
const RC = [1500, 1500, 1000, 1500];
const SITL = { address: "172.17.0.2", port: 40001 };

function setup(timeoutMs = 2000) {
  const t = new MemoryTransport();
  const link = new ArduPilotJsonLink(t, { outputMap: MAP, timeoutMs });
  return { t, link };
}

function asFrame(x: FirmwareFrame | LinkEvent): FirmwareFrame {
  if (x.kind !== "frame") throw new Error(`expected a frame, got ${JSON.stringify(x)}`);
  return x;
}

/** Steps one frame the way the session does: take it, reply with the state at time t. */
async function step(link: ArduPilotJsonLink, t: number): Promise<FirmwareFrame> {
  const f = asFrame(await link.nextFrame());
  link.reply(restSensors(t), RC);
  return f;
}

describe("classifyFrame", () => {
  const last = { frameCount: 10, sender: "a:1" };
  test.each([
    ["first packet", undefined, 7, "a:1", { kind: "new", missedFrames: 0 }],
    ["next frame", last, 11, "a:1", { kind: "new", missedFrames: 0 }],
    ["gap", last, 14, "a:1", { kind: "new", missedFrames: 3 }],
    ["re-send", last, 10, "a:1", { kind: "duplicate" }],
    ["frame count went back", last, 0, "a:1", { kind: "reset", previousFrameCount: 10 }],
    ["same count, new sender", last, 10, "b:2", { kind: "reset", previousFrameCount: 10 }],
    ["new sender, higher count", last, 12, "b:2", { kind: "reset", previousFrameCount: 10 }],
  ] as const)("%s", (_name, l, count, sender, expected) => {
    expect(classifyFrame(l, count, sender)).toEqual(expected);
  });
});

describe("ArduPilotJsonLink with recorded packets", () => {
  test("lockstep: each frame is answered once, to its sender, byte for byte", async () => {
    const { t, link } = setup();
    for (const n of [0, 1, 2, 3, 4]) t.deliver(recorded(n), SITL.address, SITL.port);
    const counts: number[] = [];
    for (let i = 0; i < 5; i++) {
      const f = await step(link, (i + 1) / 1200);
      counts.push(f.frameCount);
      expect(f.frameRateHz).toBe(1200);
      expect(f.dtS).toBe(1 / 1200);
      expect(f.missedFrames).toBe(0);
      expect(f.raw).toEqual(new Array(16).fill(0));
      expect(f.actuators).toEqual({ throttle: 0, motor1: 0 });
    }
    expect(counts).toEqual([0, 1, 2, 3, 4]);
    expect(t.sent.map((d) => [d.address, d.port])).toEqual(
      new Array(5).fill([SITL.address, SITL.port]),
    );
    expect(t.sentText()).toEqual(
      [1, 2, 3, 4, 5].map((i) => encodeReply(restSensors(i / 1200), RC)),
    );
    expect(t.sentText()[0]).toBe(
      '{"timestamp":0.0008333333333333334,"imu":{"gyro":[0,0,0],"accel_body":[0,0,-9.80665]},' +
        '"position":[0,0,0],"velocity":[0,0,0],"quaternion":[1,0,0,0],' +
        '"rc":{"rc_1":1500,"rc_2":1500,"rc_3":1000,"rc_4":1500}}\n',
    );
    expect(link.stats()).toMatchObject({ frames: 5, duplicatesResent: 0, missedFrames: 0 });
  });

  test("recorded re-send after a reply: the previous reply goes out again, no step", async () => {
    const [first, resend] = recordedPackets();
    expect(resend?.note).toMatch(/re-send/);
    const { t, link } = setup();
    t.deliver(first?.bytes ?? new Uint8Array(), SITL.address, SITL.port);
    await step(link, 0.25);
    t.deliver(resend?.bytes ?? new Uint8Array(), SITL.address, SITL.port);
    expect(t.sent).toHaveLength(2);
    expect(t.sent[1]?.data).toEqual(t.sent[0]?.data);
    expect(t.sent[1]).toMatchObject(SITL);
    expect(link.stats()).toMatchObject({ frames: 1, duplicatesResent: 1 });
    // No frame was queued for the duplicate: the next call waits for a new one.
    t.deliver(recorded(1), SITL.address, SITL.port);
    expect(asFrame(await link.nextFrame()).frameCount).toBe(1);
  });

  test("re-send before the reply (frame still being stepped) is dropped", async () => {
    const { t, link } = setup();
    t.deliver(recorded(0), SITL.address, SITL.port);
    const f = asFrame(await link.nextFrame());
    t.deliver(recorded(0), SITL.address, SITL.port); // SITL's re-send while we step
    expect(t.sent).toHaveLength(0);
    link.reply(restSensors(f.dtS), RC);
    expect(t.sent).toHaveLength(1);
    expect(link.stats()).toMatchObject({ duplicatesIgnored: 1, duplicatesResent: 0 });
  });

  test("gap: reported in missedFrames, the step still comes from frame_rate", async () => {
    const { t, link } = setup();
    t.deliver(recorded(4), SITL.address, SITL.port);
    await step(link, 0);
    t.deliver(recorded(35996), SITL.address, SITL.port);
    const f = await step(link, 1 / 1200);
    expect(f.frameCount).toBe(35996);
    // 35996 - 4 - 1 frame counts were skipped.
    expect(f.missedFrames).toBe(35991);
    expect(f.dtS).toBe(1 / 1200);
    expect(link.stats().missedFrames).toBe(35991);
  });

  test("SITL restart: reset event, then the new frame 0; old replies are not re-sent", async () => {
    const { t, link } = setup();
    for (const n of [35996, 35997, 35998, 35999, 36000]) {
      t.deliver(recorded(n), SITL.address, SITL.port);
      await step(link, n / 1200);
    }
    // A restarted SITL starts again at frame 0 (recorded start-up packet), here from a new port.
    t.deliver(recorded(0), SITL.address, 40002);
    expect(await link.nextFrame()).toEqual({
      kind: "reset",
      previousFrameCount: 36000,
      frameCount: 0,
    });
    const f = asFrame(await link.nextFrame());
    expect(f.frameCount).toBe(0);
    expect(f.missedFrames).toBe(0);
    // Its re-send before our answer is dropped, not answered with the old instance's reply.
    t.deliver(recorded(0), SITL.address, 40002);
    expect(t.sent).toHaveLength(5);
    link.reply(restSensors(0), RC);
    expect(t.sent).toHaveLength(6);
    expect(t.sent[5]).toMatchObject({ address: SITL.address, port: 40002 });
    expect(t.sentText()[5]).toBe(encodeReply(restSensors(0), RC));
    expect(link.stats()).toMatchObject({ resets: 1, duplicatesIgnored: 1 });
  });

  test("restart from the same sender: frame count goes back", async () => {
    const { t, link } = setup();
    t.deliver(recorded(36000));
    await step(link, 30);
    t.deliver(recorded(1));
    expect((await link.nextFrame()).kind).toBe("reset");
    expect(asFrame(await link.nextFrame()).frameCount).toBe(1);
  });

  test("restart while a frame is being stepped: that reply is dropped", async () => {
    const { t, link } = setup();
    t.deliver(recorded(36000));
    await link.nextFrame();
    t.deliver(recorded(0), SITL.address, 40002);
    link.reply(restSensors(30), RC); // the session finishes the old step
    expect(t.sent).toHaveLength(0);
    expect((await link.nextFrame()).kind).toBe("reset");
    expect(asFrame(await link.nextFrame()).frameCount).toBe(0);
    expect(link.stats().staleReplies).toBe(1);
  });

  test("restart while frames of the old instance are still queued: they are dropped", async () => {
    const { t, link } = setup();
    t.deliver(recorded(35999));
    t.deliver(recorded(36000));
    t.deliver(recorded(0), SITL.address, 40002);
    expect(await link.nextFrame()).toMatchObject({ kind: "reset", previousFrameCount: 36000 });
    expect(asFrame(await link.nextFrame()).frameCount).toBe(0);
  });

  test("a frame delivered while nextFrame() waits resolves it", async () => {
    const { t, link } = setup();
    const p = link.nextFrame();
    t.deliver(recorded(3));
    expect(asFrame(await p).frameCount).toBe(3);
  });

  test("timeout: no new frame within the timeout gives a timeout event", async () => {
    const { link } = setup(30);
    const t0 = performance.now();
    expect(await link.nextFrame()).toEqual({ kind: "timeout", waitedMs: 30 });
    expect(performance.now() - t0).toBeGreaterThanOrEqual(25);
  });

  test("timeout also while SITL only re-sends a frame we already answered", async () => {
    const { t, link } = setup(30);
    t.deliver(recorded(0));
    await step(link, 0);
    const p = link.nextFrame();
    t.deliver(recorded(0));
    expect(await p).toEqual({ kind: "timeout", waitedMs: 30 });
    expect(t.sent).toHaveLength(2);
  });

  test("anything that is not a servo packet is counted and ignored", async () => {
    const { t, link } = setup(30);
    t.deliver(new TextEncoder().encode("hello"));
    t.deliver(recorded(0).subarray(0, 20));
    expect((await link.nextFrame()).kind).toBe("timeout");
    expect(link.stats().invalidPackets).toBe(2);
  });

  test("never sends a non-finite value: reply throws and nothing goes out", async () => {
    const { t, link } = setup();
    t.deliver(recorded(0));
    await link.nextFrame();
    expect(() => link.reply({ ...restSensors(0), velocityNed: [0, Number.NaN, 0] }, RC)).toThrow(
      NonFiniteValueError,
    );
    expect(() => link.reply(restSensors(0), [Number.POSITIVE_INFINITY])).toThrow(
      NonFiniteValueError,
    );
    expect(t.sent).toHaveLength(0);
  });

  test("contract misuse is an error, not a silent desync", async () => {
    const { t, link } = setup();
    expect(() => link.reply(restSensors(0), RC)).toThrow(/without a frame/);
    t.deliver(recorded(0));
    await link.nextFrame();
    await expect(link.nextFrame()).rejects.toThrow(/reply to frame 0/);
    link.reply(restSensors(0), RC);
    expect(() => link.reply(restSensors(0), RC)).toThrow(/without a frame/);
    const p = link.nextFrame();
    await expect(link.nextFrame()).rejects.toThrow(/again/);
    t.deliver(recorded(1));
    await p;
  });

  test("close rejects a waiting nextFrame() and closes the transport", async () => {
    const { t, link } = setup();
    const p = link.nextFrame();
    await link.close();
    await expect(p).rejects.toBeInstanceOf(LinkClosedError);
    await expect(link.nextFrame()).rejects.toBeInstanceOf(LinkClosedError);
    expect(t.closed).toBe(true);
  });

  test("transport errors are counted, not thrown", () => {
    const { t, link } = setup();
    t.fail(new Error("EHOSTUNREACH"));
    expect(link.stats().transportErrors).toBe(1);
    expect(link.lastTransportError?.message).toBe("EHOSTUNREACH");
  });

  test("an invalid output map is rejected up front", () => {
    expect(
      () =>
        new ArduPilotJsonLink(new MemoryTransport(), {
          outputMap: [{ channel: 0, actuator: "m", kind: "motor", pwmMinUs: 1000, pwmMaxUs: 2000 }],
        }),
    ).toThrow(RangeError);
  });
});

describe("ArduPilotJsonLink over real UDP on loopback", () => {
  test("receives a recorded packet and answers the sender's address and port", async () => {
    const transport = await openUdpTransport(0, "127.0.0.1");
    const link = new ArduPilotJsonLink(transport, { outputMap: MAP, timeoutMs: 2000 });
    const sitl = await openUdpTransport(0, "127.0.0.1");
    const replies: string[] = [];
    sitl.onMessage((d) => replies.push(new TextDecoder().decode(d.data)));
    sitl.onError(() => {});
    try {
      sitl.send(recorded(36000), "127.0.0.1", transport.localPort);
      const f = asFrame(await link.nextFrame());
      expect(f.frameCount).toBe(36000);
      expect(f.raw.slice(0, 5)).toEqual([1500, 1500, 1100, 1500, 1000]);
      // Throttle SERVO3 at 1100 µs: (1100 - 1000) / (2000 - 1000) = 0.1.
      expect(f.actuators.throttle).toBeCloseTo(0.1, 12);
      expect(f.actuators.motor1).toBe(0);
      link.reply(restSensors(30), RC);
      for (let i = 0; i < 100 && replies.length === 0; i++) {
        await new Promise((r) => setTimeout(r, 10));
      }
      expect(replies).toEqual([encodeReply(restSensors(30), RC)]);
    } finally {
      await link.close();
      await sitl.close();
    }
  });
});
