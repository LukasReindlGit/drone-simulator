// Smoke test against the real, unmodified ArduPlane SITL container (docker/sitl).
//
// The SITL part is skipped unless SITL_SMOKE=1. Run it with scripts/sitl-smoke.sh, which builds the
// image, starts SITL with --model JSON:127.0.0.1 and runs this file inside SITL's network namespace.
// It talks raw UDP on purpose, to see SITL's own behaviour (re-send interval, stepping) without the
// FirmwareLink's handling in between; link-sitl.test.ts tests the link itself. The decoder and the
// reply encoder are the real ones (servo-packet.ts, json-reply.ts).
import { createSocket, type Socket } from "node:dgram";
import { describe, expect, test } from "vitest";
import { encodeReply } from "./json-reply.js";
import { decodeServoPacket, FDM_PORT, type ServoPacket } from "./servo-packet.js";
import { restSensors } from "./test-helpers.js";

/** The smallest reply SITL accepts: all required fields, at rest and level at the origin. */
const restReply = (timestampS: number) => encodeReply(restSensors(timestampS), []);

interface Received {
  packet: ServoPacket;
  address: string;
  port: number;
  atMs: number;
}

/** Collects servo packets from a bound UDP socket and hands them out one at a time. */
class PacketQueue {
  private readonly items: Received[] = [];
  private waiter: ((r: Received) => void) | undefined;

  constructor(socket: Socket) {
    socket.on("message", (msg, rinfo) => {
      const packet = decodeServoPacket(msg);
      if (packet === undefined) return;
      const r = { packet, address: rinfo.address, port: rinfo.port, atMs: performance.now() };
      const w = this.waiter;
      if (w !== undefined) {
        this.waiter = undefined;
        w(r);
      } else {
        this.items.push(r);
      }
    });
  }

  next(timeoutMs: number): Promise<Received> {
    const r = this.items.shift();
    if (r !== undefined) return Promise.resolve(r);
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        this.waiter = undefined;
        reject(new Error(`no servo packet from SITL within ${timeoutMs} ms`));
      }, timeoutMs);
      this.waiter = (x) => {
        clearTimeout(timer);
        resolve(x);
      };
    });
  }
}

describe.skipIf(process.env.SITL_SMOKE !== "1")("ArduPlane SITL, JSON backend", () => {
  test("sends servo packets, re-sends without a reply, and advances on minimal replies", async () => {
    const socket = createSocket("udp4");
    await new Promise<void>((resolve) => socket.bind(FDM_PORT, "127.0.0.1", resolve));
    const queue = new PacketQueue(socket);
    const send = (line: string, to: Received) =>
      new Promise<void>((resolve, reject) =>
        socket.send(line, to.port, to.address, (err) => (err ? reject(err) : resolve())),
      );

    try {
      // 1. A servo packet arrives. SITL keeps re-sending it while nobody answers.
      const first = await queue.next(30_000);
      expect(first.packet.frameRateHz).toBeGreaterThan(0);
      for (const pwm of first.packet.pwm) expect(pwm).toBeLessThanOrEqual(2200);

      // 2. Measure the re-send interval: the next packet with no reply in between.
      const resent = await queue.next(10_000);
      const resendMs = resent.atMs - first.atMs;
      expect(resent.packet.frameCount).toBe(first.packet.frameCount);
      expect(resendMs).toBeGreaterThan(500);
      expect(resendMs).toBeLessThan(3000);

      // 3. Lockstep: answer each new frame with time advanced by one frame period. SITL must step
      // and send the next frame. A duplicate frame_count gets the previous reply again.
      const steps = 400;
      let t = 0;
      let current = resent;
      let lastReply = restReply(t);
      await send(lastReply, current);
      const counts: number[] = [current.packet.frameCount];
      while (counts.length <= steps) {
        const r = await queue.next(5_000);
        const last = counts[counts.length - 1] as number;
        if (r.packet.frameCount === last) {
          await send(lastReply, r);
          continue;
        }
        counts.push(r.packet.frameCount);
        t += 1 / r.packet.frameRateHz;
        lastReply = restReply(t);
        current = r;
        await send(lastReply, current);
      }

      // Each accepted reply advances SITL by exactly one frame.
      for (let i = 1; i < counts.length; i++) {
        expect(counts[i]).toBe((counts[i - 1] as number) + 1);
      }
      console.info(
        `SITL smoke: ${steps} steps, frame_count ${counts[0]}..${counts[steps]}, ` +
          `frame_rate ${current.packet.frameRateHz} Hz, re-send after ${resendMs.toFixed(0)} ms, ` +
          `${first.packet.pwm.length} channels, first pwm ${JSON.stringify(first.packet.pwm)}`,
      );
    } finally {
      socket.close();
    }
  }, 60_000);
});
