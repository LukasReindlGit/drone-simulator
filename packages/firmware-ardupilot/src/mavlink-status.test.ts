import { createServer, type Socket } from "node:net";
import { describe, expect, test } from "vitest";
import {
  crcX25,
  decodeHeartbeat,
  decodePrearm,
  decodeStatusText,
  MavlinkParser,
  MavlinkStatusClient,
} from "./mavlink-status.js";

const CRC_EXTRA: Record<number, number> = { 0: 50, 1: 124, 253: 83, 30: 39 };

/** A MAVLink 2 frame, built by hand per the serialization spec. */
function v2(msgId: number, payload: number[], sysId = 1, compId = 1, seq = 0): Uint8Array {
  const header = [
    payload.length,
    0,
    0,
    seq,
    sysId,
    compId,
    msgId & 0xff,
    (msgId >> 8) & 0xff,
    msgId >> 16,
  ];
  const crc = crcX25([CRC_EXTRA[msgId] as number], crcX25([...header, ...payload]));
  return Uint8Array.from([0xfd, ...header, ...payload, crc & 0xff, crc >> 8]);
}

/** A MAVLink 1 frame. */
function v1(msgId: number, payload: number[], sysId = 1, compId = 1): Uint8Array {
  const header = [payload.length, 0, sysId, compId, msgId];
  const crc = crcX25([CRC_EXTRA[msgId] as number], crcX25([...header, ...payload]));
  return Uint8Array.from([0xfe, ...header, ...payload, crc & 0xff, crc >> 8]);
}

/** HEARTBEAT payload: custom_mode u32 LE, type, autopilot, base_mode, system_status, version. */
function heartbeat(customMode: number, armed: boolean): number[] {
  return [
    customMode & 0xff,
    (customMode >> 8) & 0xff,
    (customMode >> 16) & 0xff,
    customMode >>> 24,
    1, // MAV_TYPE_FIXED_WING
    3, // MAV_AUTOPILOT_ARDUPILOTMEGA
    armed ? 0x81 : 0x01,
    4, // MAV_STATE_ACTIVE
    3,
  ];
}

function statusText(text: string, severity = 6): number[] {
  const bytes = [...new TextEncoder().encode(text)];
  return [severity, ...bytes, ...new Array(50 - bytes.length).fill(0), 0, 0, 0];
}

/** u32 little-endian. */
const u32 = (x: number) => [x & 0xff, (x >> 8) & 0xff, (x >> 16) & 0xff, x >>> 24];

/** SYS_STATUS payload (31 bytes): present, enabled, health (u32 each), then 19 bytes of zeros. */
function sysStatus(present: number, health: number): number[] {
  return [...u32(present), ...u32(present), ...u32(health), ...new Array(19).fill(0)];
}

/** MAV_SYS_STATUS_PREARM_CHECK = 268435456 (common.xml), plus a gyro bit (1) as a neighbour. */
const PREARM = 268435456;

const concat = (...parts: Uint8Array[]) => Uint8Array.from(parts.flatMap((p) => [...p]));

describe("crcX25", () => {
  test("CRC-16/MCRF4XX check value of '123456789' is 0x6F91", () => {
    expect(crcX25(new TextEncoder().encode("123456789"))).toBe(0x6f91);
  });
});

describe("MavlinkParser", () => {
  test("decodes MAVLink 2 and MAVLink 1 heartbeats", () => {
    const p = new MavlinkParser();
    const [a, b] = p.push(concat(v2(0, heartbeat(18, true)), v1(0, heartbeat(19, false))));
    expect(decodeHeartbeat(a?.payload as Uint8Array)).toMatchObject({
      customMode: 18,
      armed: true,
    });
    expect(decodeHeartbeat(b?.payload as Uint8Array)).toMatchObject({
      customMode: 19,
      armed: false,
      type: 1,
      autopilot: 3,
    });
  });

  test("pads a MAVLink 2 payload whose trailing zeros were trimmed", () => {
    const full = heartbeat(18, false);
    const trimmed = full.slice(0, 8); // mavlink_version byte left out: the frame says len 8
    const [m] = new MavlinkParser().push(v2(0, trimmed));
    expect(m?.payload.length).toBe(9);
    expect(decodeHeartbeat(m?.payload as Uint8Array).customMode).toBe(18);
  });

  test("frames split across chunks, garbage in between, and unknown messages are skipped", () => {
    const stream = concat(
      Uint8Array.from([0x00, 0x42, 0x13]),
      v2(30, new Array(28).fill(1)), // ATTITUDE: not decoded
      v2(253, statusText("PreArm: test")),
      v2(0, heartbeat(17, false)),
    );
    const p = new MavlinkParser();
    const out = [
      ...p.push(stream.subarray(0, 20)),
      ...p.push(stream.subarray(20, 50)),
      ...p.push(stream.subarray(50)),
    ];
    expect(out.map((m) => m.msgId)).toEqual([253, 0]);
    expect(decodeStatusText(out[0]?.payload as Uint8Array)).toEqual({
      severity: 6,
      text: "PreArm: test",
    });
  });

  test("a frame with a bad checksum is dropped and the parser resynchronises", () => {
    const bad = v2(0, heartbeat(18, true));
    bad[bad.length - 1] = (bad[bad.length - 1] as number) ^ 0xff;
    const p = new MavlinkParser();
    // A stray start byte inside the bad frame may claim a long frame; the parser then waits for
    // enough data to rule it out. The padding stands in for the rest of a live stream.
    const out = [
      ...p.push(concat(bad, v2(0, heartbeat(19, false)))),
      ...p.push(new Uint8Array(300)),
    ];
    expect(out.length).toBe(1);
    expect(decodeHeartbeat(out[0]?.payload as Uint8Array).customMode).toBe(19);
  });

  test("a stray start byte claiming an unknown message does not swallow the frames after it", () => {
    // 0xfe, len 20, …, msg id 30: a would-be MAVLink 1 ATTITUDE frame spanning the heartbeat.
    const stray = Uint8Array.from([0xfe, 20, 0, 1, 1, 30]);
    const p = new MavlinkParser();
    const out = [
      ...p.push(concat(stray, v2(0, heartbeat(18, true)))),
      ...p.push(new Uint8Array(300)),
    ];
    expect(out.map((m) => decodeHeartbeat(m.payload).customMode)).toEqual([18]);
  });

  test("SYS_STATUS: the pre-arm bit of health, null when not reported", () => {
    const [ok, failing, none] = new MavlinkParser().push(
      concat(
        v2(1, sysStatus(PREARM | 1, PREARM | 1)),
        v1(1, sysStatus(PREARM | 1, 1)),
        v2(1, sysStatus(1, 1)),
      ),
    );
    expect(decodePrearm(ok?.payload as Uint8Array)).toBe(true);
    expect(decodePrearm(failing?.payload as Uint8Array)).toBe(false);
    expect(decodePrearm(none?.payload as Uint8Array)).toBeNull();
  });

  test("a status text of exactly 50 characters has no terminator", () => {
    const text = "x".repeat(50);
    const [m] = new MavlinkParser().push(v2(253, statusText(text)));
    expect(decodeStatusText(m?.payload as Uint8Array).text).toBe(text);
  });
});

describe("MavlinkStatusClient", () => {
  test("tracks armed state, mode and status texts of the autopilot only", async () => {
    const server = createServer((socket) => {
      socket.write(v2(0, heartbeat(18, false)));
      socket.write(v2(253, statusText("Throttle armed")));
      socket.write(v2(0, heartbeat(18, true)));
      socket.write(v2(0, heartbeat(0, false), 1, 2)); // another component: ignored
      socket.write(v2(1, sysStatus(PREARM, PREARM)));
      socket.write(v2(0, heartbeat(20, true)));
    });
    await new Promise<void>((resolve) => server.listen(0, "127.0.0.1", resolve));
    const address = server.address();
    if (address === null || typeof address === "string") throw new Error("no port");
    const client = await MavlinkStatusClient.connect("127.0.0.1", address.port);
    try {
      for (let i = 0; i < 100 && client.status.mode !== "QLAND"; i++) {
        await new Promise((r) => setTimeout(r, 10));
      }
      expect(client.status).toEqual({
        connected: true,
        armed: true,
        mode: "QLAND",
        texts: ["Throttle armed"],
        armChanges: 1,
        readyToArm: true,
      });
    } finally {
      client.close();
      await new Promise((r) => server.close(r));
    }
  });

  test("`closed` tells a close from the other side (SITL gone) from our own close", async () => {
    const server = createServer((socket) => socket.end());
    await new Promise<void>((resolve) => server.listen(0, "127.0.0.1", resolve));
    const address = server.address();
    if (address === null || typeof address === "string") throw new Error("no port");
    try {
      const dropped = await MavlinkStatusClient.connect("127.0.0.1", address.port);
      expect(await dropped.closed).toEqual({ byUs: false });
      dropped.close();
    } finally {
      await new Promise((r) => server.close(r));
    }
    const sockets: Socket[] = [];
    const held = createServer((s) => sockets.push(s));
    await new Promise<void>((resolve) => held.listen(0, "127.0.0.1", resolve));
    const heldAddress = held.address();
    if (heldAddress === null || typeof heldAddress === "string") throw new Error("no port");
    const ours = await MavlinkStatusClient.connect("127.0.0.1", heldAddress.port);
    ours.close();
    expect(await ours.closed).toEqual({ byUs: true });
    for (const s of sockets) s.destroy();
    await new Promise((r) => held.close(r));
  });
});
