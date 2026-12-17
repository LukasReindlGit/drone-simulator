// Smoke test against the real, unmodified ArduPlane SITL container (docker/sitl).
//
// The SITL part is skipped unless SITL_SMOKE=1. Run it with scripts/sitl-smoke.sh, which builds the
// image, starts SITL with --model JSON:127.0.0.1 and runs this file inside SITL's network namespace.
// The packet decoder below is test scaffolding only; the real FirmwareLink is issue #4.
import { createSocket, type Socket } from "node:dgram";
import { describe, expect, test } from "vitest";

/** UDP port the physics listens on; SITL sends its servo packets here (SIM_JSON.h, control_port). */
const FDM_PORT = 9002;
/** Magic numbers of servo_packet_16 and servo_packet_32 in ArduPilot libraries/SITL/SIM_JSON.h. */
const MAGIC_16 = 18458;
const MAGIC_32 = 29569;
/** Standard acceleration of gravity g_n in m/s², fixed by the 3rd CGPM (1901). */
const STANDARD_GRAVITY = 9.80665;

interface ServoPacket {
  frameRate: number;
  frameCount: number;
  pwm: number[];
}

/**
 * Decodes SITL's servo packet: uint16 magic, uint16 frame_rate, uint32 frame_count, then 16 or 32
 * uint16 PWM values in µs. It is a raw C struct in host byte order (SIM_JSON.h); SITL runs on
 * x86-64 or arm64 here, both little-endian. Returns undefined for anything else.
 */
function decodeServoPacket(buf: Buffer): ServoPacket | undefined {
  if (buf.length < 8) return undefined;
  const magic = buf.readUInt16LE(0);
  const channels = magic === MAGIC_16 ? 16 : magic === MAGIC_32 ? 32 : 0;
  if (channels === 0 || buf.length !== 8 + 2 * channels) return undefined;
  const pwm: number[] = [];
  for (let i = 0; i < channels; i++) pwm.push(buf.readUInt16LE(8 + 2 * i));
  return { frameRate: buf.readUInt16LE(2), frameCount: buf.readUInt32LE(4), pwm };
}

/**
 * The smallest reply SITL accepts: all required fields, aircraft at rest and level at the origin.
 * At rest an accelerometer measures the specific force -g along body z (FRD, z down), not zero.
 * The quaternion is [w, x, y, z]; SIM_JSON.cpp copies the array into Quaternion q1..q4 and q1 is w.
 */
function restReply(timestampS: number): string {
  return `${JSON.stringify({
    timestamp: timestampS,
    imu: { gyro: [0, 0, 0], accel_body: [0, 0, -STANDARD_GRAVITY] },
    position: [0, 0, 0],
    velocity: [0, 0, 0],
    quaternion: [1, 0, 0, 0],
  })}\n`;
}

describe("servo packet decoder", () => {
  test("decodes a hand-built 16-channel packet", () => {
    const buf = Buffer.alloc(8 + 32);
    buf.writeUInt16LE(18458, 0);
    buf.writeUInt16LE(400, 2);
    buf.writeUInt32LE(70000, 4);
    for (let i = 0; i < 16; i++) buf.writeUInt16LE(1000 + i, 8 + 2 * i);
    const p = decodeServoPacket(buf);
    expect(p?.frameRate).toBe(400);
    expect(p?.frameCount).toBe(70000);
    expect(p?.pwm).toHaveLength(16);
    expect(p?.pwm[15]).toBe(1015);
  });

  test("rejects a wrong magic or a wrong length", () => {
    const buf = Buffer.alloc(8 + 32);
    buf.writeUInt16LE(1234, 0);
    expect(decodeServoPacket(buf)).toBeUndefined();
    buf.writeUInt16LE(29569, 0); // 32-channel magic with a 16-channel body
    expect(decodeServoPacket(buf)).toBeUndefined();
  });

  test("rest reply has the required fields and is newline-framed", () => {
    const line = restReply(0.5);
    expect(line.endsWith("\n")).toBe(true);
    const msg = JSON.parse(line);
    expect(msg.timestamp).toBe(0.5);
    expect(msg.imu.accel_body).toEqual([0, 0, -9.80665]);
    expect(msg.quaternion).toEqual([1, 0, 0, 0]);
  });
});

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
      expect(first.packet.frameRate).toBeGreaterThan(0);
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
        t += 1 / r.packet.frameRate;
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
          `frame_rate ${current.packet.frameRate} Hz, re-send after ${resendMs.toFixed(0)} ms, ` +
          `${first.packet.pwm.length} channels, first pwm ${JSON.stringify(first.packet.pwm)}`,
      );
    } finally {
      socket.close();
    }
  }, 60_000);
});
