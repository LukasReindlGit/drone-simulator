import { describe, expect, test } from "vitest";
import { decodeServoPacket, SERVO_MAGIC_16, SERVO_MAGIC_32 } from "./servo-packet.js";
import { recorded, recordedPackets } from "./test-helpers.js";

describe("decodeServoPacket", () => {
  test("decodes the first recorded packet: 1200 Hz, frame 0, 16 channels, all outputs off", () => {
    const p = decodeServoPacket(recorded(0));
    expect(p).toEqual({ frameRateHz: 1200, frameCount: 0, pwm: new Array(16).fill(0) });
  });

  test("decodes a recorded packet after the firmware initialised its outputs", () => {
    const p = decodeServoPacket(recorded(36000));
    expect(p?.frameCount).toBe(36000);
    // SERVO1..4 at trim/idle, SERVO5..8 (QuadPlane motors) at 1000 µs, the rest off.
    expect(p?.pwm).toEqual([
      1500, 1500, 1100, 1500, 1000, 1000, 1000, 1000, 0, 0, 0, 0, 0, 0, 0, 0,
    ]);
  });

  test("every recorded packet decodes, with the frame count the recorder saw", () => {
    for (const r of recordedPackets()) {
      expect(decodeServoPacket(r.bytes)?.frameCount, r.note).toBe(r.frameCount);
    }
  });

  test("decodes a hand-built 32-channel packet", () => {
    const buf = Buffer.alloc(8 + 64);
    buf.writeUInt16LE(SERVO_MAGIC_32, 0);
    buf.writeUInt16LE(400, 2);
    buf.writeUInt32LE(0xfffffffe, 4);
    for (let i = 0; i < 32; i++) buf.writeUInt16LE(1000 + i, 8 + 2 * i);
    const p = decodeServoPacket(buf);
    expect(p?.frameRateHz).toBe(400);
    expect(p?.frameCount).toBe(0xfffffffe);
    expect(p?.pwm).toHaveLength(32);
    expect(p?.pwm[31]).toBe(1031);
  });

  test("reads a packet that sits at an offset inside a larger buffer", () => {
    const big = new Uint8Array(100);
    big.set(recorded(36000), 13);
    const p = decodeServoPacket(big.subarray(13, 13 + 40));
    expect(p?.frameCount).toBe(36000);
    expect(p?.pwm[2]).toBe(1100);
  });

  test("rejects a wrong magic, a wrong length, a short buffer and a frame rate of 0", () => {
    const good = Buffer.from(recorded(36000));
    const wrongMagic = Buffer.from(good);
    wrongMagic.writeUInt16LE(1234, 0);
    expect(decodeServoPacket(wrongMagic)).toBeUndefined();
    const magic32With16 = Buffer.from(good);
    magic32With16.writeUInt16LE(SERVO_MAGIC_32, 0);
    expect(decodeServoPacket(magic32With16)).toBeUndefined();
    expect(decodeServoPacket(good.subarray(0, 39))).toBeUndefined();
    expect(decodeServoPacket(Buffer.concat([good, Buffer.alloc(2)]))).toBeUndefined();
    expect(decodeServoPacket(good.subarray(0, 4))).toBeUndefined();
    const zeroRate = Buffer.from(good);
    zeroRate.writeUInt16LE(0, 2);
    expect(decodeServoPacket(zeroRate)).toBeUndefined();
    expect(good.readUInt16LE(0)).toBe(SERVO_MAGIC_16);
  });
});
