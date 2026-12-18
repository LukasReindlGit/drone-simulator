// A minimal, read-only MAVLink reader: armed state, flight mode, pre-arm state and status texts of
// ArduPlane.
// Enough for headless tests to see what the firmware does; the session's full MAVLink client comes
// later (docs/07-architecture.md section 4, "MAVLink"). Wire format: MAVLink 1 and 2 serialization
// (mavlink.io/en/guide/serialization.html), message definitions from common.xml.
import { connect, type Socket } from "node:net";
import { PLANE_MODE } from "./copter-tailsitter.js";

/**
 * HEARTBEAT (id 0), SYS_STATUS (id 1) and STATUSTEXT (id 253): the only messages decoded.
 * CRC_EXTRA from common.xml; `minLength` is the payload without MAVLink 2 extension fields.
 */
const MESSAGES: Record<number, { crcExtra: number; minLength: number }> = {
  0: { crcExtra: 50, minLength: 9 },
  1: { crcExtra: 124, minLength: 31 },
  253: { crcExtra: 83, minLength: 51 },
};
/**
 * MAV_SYS_STATUS_PREARM_CHECK (common.xml, MAV_SYS_STATUS_SENSOR): set in "present" when the
 * autopilot reports its pre-arm checks, and in "health" while they pass.
 */
export const SYS_STATUS_PREARM_CHECK = 0x10000000;
const STX_V1 = 0xfe;
const STX_V2 = 0xfd;
/** MAV_MODE_FLAG_SAFETY_ARMED in HEARTBEAT.base_mode. */
const MODE_FLAG_ARMED = 0x80;
/** MAVLINK_IFLAG_SIGNED: a 13-byte signature follows the checksum. */
const IFLAG_SIGNED = 0x01;

export interface MavlinkMessage {
  msgId: number;
  sysId: number;
  compId: number;
  /** Payload, zero-padded to the message's full length (MAVLink 2 trims trailing zeros). */
  payload: Uint8Array;
}

/** CRC-16/MCRF4XX ("X.25" in the MAVLink docs), as MAVLink's crc_accumulate. */
export function crcX25(bytes: Iterable<number>, crc = 0xffff): number {
  let c = crc;
  for (const b of bytes) {
    let tmp = (b ^ (c & 0xff)) & 0xff;
    tmp = (tmp ^ (tmp << 4)) & 0xff;
    c = ((c >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xffff;
  }
  return c;
}

/**
 * Splits a byte stream into MAVLink frames. Returns HEARTBEAT and STATUSTEXT messages whose
 * checksum is correct and skips everything else byte by byte. A stray start byte that claims a
 * frame longer than the data so far holds parsing until enough bytes have arrived to rule it out,
 * which on a live stream is a short delay, never a loss.
 */
export class MavlinkParser {
  private buf = new Uint8Array(0);

  push(chunk: Uint8Array): MavlinkMessage[] {
    const joined = new Uint8Array(this.buf.length + chunk.length);
    joined.set(this.buf);
    joined.set(chunk, this.buf.length);
    const out: MavlinkMessage[] = [];
    let i = 0;
    while (i < joined.length) {
      const stx = joined[i];
      if (stx !== STX_V1 && stx !== STX_V2) {
        i++;
        continue;
      }
      const v2 = stx === STX_V2;
      const headerLength = v2 ? 10 : 6;
      if (joined.length - i < headerLength) break;
      const len = joined[i + 1] as number;
      const signed = v2 && ((joined[i + 2] as number) & IFLAG_SIGNED) !== 0;
      const frameLength = headerLength + len + 2 + (signed ? 13 : 0);
      if (joined.length - i < frameLength) break;
      const msgId = v2
        ? (joined[i + 7] as number) |
          ((joined[i + 8] as number) << 8) |
          ((joined[i + 9] as number) << 16)
        : (joined[i + 5] as number);
      // Only a frame whose checksum checks out is consumed whole. For any other message the
      // checksum cannot be verified (its CRC_EXTRA is not in the table), so the start byte may be
      // a stray byte inside another frame: move on by one byte and keep looking.
      const def = MESSAGES[msgId];
      const crcEnd = i + headerLength + len;
      const wire = (joined[crcEnd] as number) | ((joined[crcEnd + 1] as number) << 8);
      if (
        def === undefined ||
        crcX25([def.crcExtra], crcX25(joined.subarray(i + 1, crcEnd))) !== wire
      ) {
        i++;
        continue;
      }
      const payload = new Uint8Array(Math.max(def.minLength, len));
      payload.set(joined.subarray(i + headerLength, crcEnd));
      out.push({
        msgId,
        sysId: joined[i + (v2 ? 5 : 3)] as number,
        compId: joined[i + (v2 ? 6 : 4)] as number,
        payload,
      });
      i += frameLength;
    }
    this.buf = joined.slice(i);
    return out;
  }
}

export interface Heartbeat {
  customMode: number;
  type: number;
  autopilot: number;
  baseMode: number;
  systemStatus: number;
  armed: boolean;
}

/** HEARTBEAT fields in wire order (sorted by size): custom_mode u32, type, autopilot, base_mode, system_status. */
export function decodeHeartbeat(p: Uint8Array): Heartbeat {
  const view = new DataView(p.buffer, p.byteOffset, p.byteLength);
  const baseMode = p[6] as number;
  return {
    customMode: view.getUint32(0, true),
    type: p[4] as number,
    autopilot: p[5] as number,
    baseMode,
    systemStatus: p[7] as number,
    armed: (baseMode & MODE_FLAG_ARMED) !== 0,
  };
}

/**
 * Whether the pre-arm checks pass, from a SYS_STATUS payload; null if the autopilot does not report
 * them. Wire order (sorted by size): onboard_control_sensors_present u32, _enabled u32, _health u32,
 * then smaller fields.
 */
export function decodePrearm(p: Uint8Array): boolean | null {
  const view = new DataView(p.buffer, p.byteOffset, p.byteLength);
  const present = view.getUint32(0, true);
  const health = view.getUint32(8, true);
  if ((present & SYS_STATUS_PREARM_CHECK) === 0) return null;
  return (health & SYS_STATUS_PREARM_CHECK) !== 0;
}

/** STATUSTEXT: severity u8, then text char[50], NUL-terminated unless it fills all 50. */
export function decodeStatusText(p: Uint8Array): { severity: number; text: string } {
  const raw = p.subarray(1, 51);
  const end = raw.indexOf(0);
  return {
    severity: p[0] as number,
    text: new TextDecoder().decode(end < 0 ? raw : raw.subarray(0, end)),
  };
}

const PLANE_MODE_NAMES = new Map<number, string>([
  [0, "MANUAL"],
  [2, "STABILIZE"],
  [5, "FBWA"],
  [10, "AUTO"],
  [11, "RTL"],
  [16, "INITIALISING"],
  ...Object.entries(PLANE_MODE).map(([name, n]): [number, string] => [n, name]),
]);

/** What the firmware last reported. */
export interface FirmwareStatus {
  /** False until the first heartbeat arrived. */
  connected: boolean;
  armed: boolean;
  /** ArduPlane mode name, or "mode <n>" for one not listed. */
  mode: string;
  /** Every status text so far, oldest first. */
  texts: string[];
  /** Number of armed↔disarmed changes seen. */
  armChanges: number;
  /** Whether the pre-arm checks pass (SYS_STATUS); null until reported. */
  readyToArm: boolean | null;
}

/**
 * Connects to ArduPilot's MAVLink TCP port and keeps a `FirmwareStatus` up to date from the
 * autopilot's (component 1) heartbeats and status texts. Sends nothing.
 */
export class MavlinkStatusClient {
  readonly status: FirmwareStatus = {
    connected: false,
    armed: false,
    mode: "unknown",
    texts: [],
    armChanges: 0,
    readyToArm: null,
  };
  private readonly parser = new MavlinkParser();
  /**
   * Resolves when the connection has closed, by `close()` or from the other side. ArduPilot SITL
   * keeps its MAVLink TCP connection open while it runs, so a close we did not ask for means the
   * SITL process is gone: the operating system closes a dead process's sockets.
   */
  readonly closed: Promise<{ byUs: boolean }>;
  private closing = false;

  private constructor(private readonly socket: Socket) {
    socket.on("data", (d: Buffer) => {
      for (const m of this.parser.push(d)) this.onMessage(m);
    });
    socket.on("error", () => {});
    this.closed = new Promise((resolve) => {
      socket.once("close", () => resolve({ byUs: this.closing }));
    });
  }

  static connect(host: string, port: number, timeoutMs = 10_000): Promise<MavlinkStatusClient> {
    return new Promise((resolve, reject) => {
      const socket = connect({ host, port });
      const timer = setTimeout(() => {
        socket.destroy();
        reject(new Error(`no MAVLink connection to ${host}:${port} within ${timeoutMs} ms`));
      }, timeoutMs);
      socket.once("connect", () => {
        clearTimeout(timer);
        resolve(new MavlinkStatusClient(socket));
      });
      socket.once("error", (e) => {
        clearTimeout(timer);
        reject(e);
      });
    });
  }

  close(): void {
    this.closing = true;
    this.socket.destroy();
  }

  private onMessage(m: MavlinkMessage): void {
    if (m.compId !== 1) return;
    if (m.msgId === 0) {
      const hb = decodeHeartbeat(m.payload);
      if (this.status.connected && hb.armed !== this.status.armed) this.status.armChanges++;
      this.status.connected = true;
      this.status.armed = hb.armed;
      this.status.mode = PLANE_MODE_NAMES.get(hb.customMode) ?? `mode ${hb.customMode}`;
    } else if (m.msgId === 1) {
      this.status.readyToArm = decodePrearm(m.payload);
    } else if (m.msgId === 253) {
      this.status.texts.push(decodeStatusText(m.payload).text);
    }
  }
}
