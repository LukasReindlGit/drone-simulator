// The gateway (docs/07-architecture.md sections 3 and 4): HTTP for the web app's static files and
// one WebSocket (`/ws`) for protocol v1. It publishes what the session reports (state snapshots at
// about 60 Hz of simulation time, session changes, the aircraft) and keeps the latest pilot input
// of the browser. It knows the session only through the callbacks below, and nothing about the
// physics internals.
import { createReadStream, statSync } from "node:fs";
import { createServer, type Server } from "node:http";
import type { AddressInfo } from "node:net";
import { extname, join, normalize, resolve, sep } from "node:path";
import type { SimModel, Skeleton } from "@drone-sim/design";
import type { FirmwareFrame } from "@drone-sim/firmware-ardupilot";
import type { TruthState } from "@drone-sim/physics";
import {
  type AircraftMessage,
  encodeMessage,
  type HostMessage,
  NEUTRAL_PILOT,
  PILOT_TIMEOUT_S,
  type PilotInput,
  PROTOCOL_VERSION,
  parseMessage,
  type SessionMessage,
  type StateMessage,
} from "@drone-sim/protocol";
import { type WebSocket, WebSocketServer } from "ws";
import type { SessionState } from "./session.js";

/** Interval of the state snapshots, s of simulation time (about 60 Hz). */
export const STATE_INTERVAL_S = 1 / 60;

/** A client whose socket holds more unsent data than this misses snapshots instead of lagging. */
const MAX_BUFFERED_BYTES = 1_000_000;

/** What the firmware reports over MAVLink; null while unknown. */
export interface FirmwareStatus {
  armed: boolean | null;
  mode: string | null;
  /** Whether the pre-arm checks pass; left out where nobody reads MAVLink's SYS_STATUS. */
  readyToArm?: boolean | null;
  /** The firmware's newest status text, if any. */
  text?: string;
}

/** The aircraft message for a loaded aircraft, and the actuators its `motors` list follows. */
export interface AircraftInfo {
  message: AircraftMessage;
  /** Actuator of each entry of `StateMessage.motors`, in order. */
  motorActuators: string[];
}

export function describeAircraft(name: string, skeleton: Skeleton, model: SimModel): AircraftInfo {
  const slots = skeleton.slots.filter((s) => s.kind === "motor");
  return {
    motorActuators: slots.map((s) => s.actuatorId),
    message: {
      v: PROTOCOL_VERSION,
      type: "aircraft",
      name,
      cg: [...model.cgBody],
      wings: skeleton.wings.map((w) => ({
        id: w.id,
        root_le: w.rootLeadingEdge,
        root_te: w.rootTrailingEdge,
        tip_le: w.tipLeadingEdge,
        tip_te: w.tipTrailingEdge,
      })),
      motors: slots.map((s) => ({
        id: s.id,
        pos: s.positionBody,
        axis: s.thrustAxisBody,
        spin: s.spin,
      })),
    },
  };
}

/** The session message for a session state and what the firmware reports. */
export function sessionMessage(state: SessionState, status: FirmwareStatus): SessionMessage {
  let detail: string | undefined;
  if (state.kind === "failed") detail = `${state.failure.kind}: ${state.failure.message}`;
  if (state.kind === "crashed") detail = state.crash.reason;
  return {
    v: PROTOCOL_VERSION,
    type: "session",
    state: state.kind,
    ...(detail === undefined ? {} : { detail }),
    armed: status.armed,
    mode: status.mode,
    ...(status.readyToArm === undefined ? {} : { ready_to_arm: status.readyToArm }),
    ...(status.text === undefined ? {} : { text: status.text }),
  };
}

export function stateMessage(
  truth: TruthState,
  motors: number[],
  rtf: number | undefined,
): StateMessage {
  return {
    v: PROTOCOL_VERSION,
    type: "state",
    t: truth.timeS,
    pos_ned: truth.positionNed,
    q_ned_frd: truth.attitudeNedFrd,
    motors,
    rtf: rtf ?? null,
    vel_ned: truth.velocityNed,
  };
}

const MIME: Record<string, string> = {
  ".html": "text/html; charset=utf-8",
  ".js": "text/javascript; charset=utf-8",
  ".css": "text/css; charset=utf-8",
  ".json": "application/json",
  ".map": "application/json",
  ".svg": "image/svg+xml",
  ".png": "image/png",
  ".ico": "image/x-icon",
  ".glb": "model/gltf-binary",
  ".gltf": "model/gltf+json",
};

export interface GatewayOptions {
  /** The built web app (`packages/web/site`). */
  staticDir: string;
  /** Default 0: any free port. */
  port?: number;
  /** Default 127.0.0.1: the gateway is not meant to face a network without a decision (#12). */
  host?: string;
  /** Simulation seconds per wall-clock second, as measured by the session. */
  realTimeFactor?: () => number | undefined;
  /** A message from a browser was not valid protocol v1. It is dropped. */
  onProtocolError?: (error: Error) => void;
  /**
   * A browser asked to start the flight over (`reset` message). Without this option a reset
   * message is a protocol error: nothing here could act on it.
   */
  onReset?: () => void;
  /** Wall-clock time in ms; the pilot timeout counts in it. Default `performance.now`. Tests inject one. */
  now?: () => number;
}

export class Gateway {
  private readonly server: Server;
  private readonly sockets = new WebSocketServer({ noServer: true, maxPayload: 4096 });
  private aircraft: AircraftInfo | undefined;
  private sessionState: SessionState = { kind: "idle" };
  private status: FirmwareStatus = { armed: null, mode: null };
  private lastSentT: number | undefined;
  private pilot: PilotInput = NEUTRAL_PILOT;
  private lastPilotSeq = Number.NEGATIVE_INFINITY;
  /** When (`now()`) the newest pilot message arrived; undefined before any. */
  private pilotAtMs: number | undefined;

  constructor(private readonly o: GatewayOptions) {
    this.server = createServer((req, res) => this.serveFile(req.url ?? "/", res));
    this.server.on("upgrade", (req, socket, head) => {
      if (new URL(req.url ?? "/", "http://x").pathname !== "/ws") {
        socket.destroy();
        return;
      }
      this.sockets.handleUpgrade(req, socket, head, (ws) => this.accept(ws));
    });
  }

  /**
   * The pilot input of the browser; neutral until the first message. When no message has arrived
   * for `PILOT_TIMEOUT_S` of wall-clock time (browser closed, gamepad unplugged, network gone) the
   * last input comes back with `failsafe` set: the firmware profile turns that into failsafe RC
   * and ArduPilot's own failsafe decides what happens (docs/07-architecture.md section 8).
   * Wall-clock, not simulation time: a vanished browser is a real-time event, also in free-run.
   */
  readonly pilotSource = {
    latest: (_simTimeS: number): PilotInput => {
      if (this.pilotAtMs === undefined) return this.pilot;
      const silentS = (this.nowMs() - this.pilotAtMs) / 1000;
      return silentS >= PILOT_TIMEOUT_S ? { ...this.pilot, failsafe: true } : this.pilot;
    },
  };

  private nowMs(): number {
    return (this.o.now ?? (() => performance.now()))();
  }

  /** Number of connected browsers. */
  get clients(): number {
    return this.sockets.clients.size;
  }

  async start(): Promise<{ port: number; url: string }> {
    await new Promise<void>((resolveListen, reject) => {
      this.server.once("error", reject);
      this.server.listen(this.o.port ?? 0, this.o.host ?? "127.0.0.1", () => {
        this.server.off("error", reject);
        resolveListen();
      });
    });
    const { port } = this.server.address() as AddressInfo;
    return { port, url: `http://${this.o.host ?? "127.0.0.1"}:${port}/` };
  }

  async close(): Promise<void> {
    for (const ws of this.sockets.clients) ws.terminate();
    await new Promise<void>((r) => this.sockets.close(() => r()));
    await new Promise<void>((r) => {
      this.server.close(() => r());
      this.server.closeAllConnections();
    });
  }

  /** The aircraft that is flown; sent to every browser now and to each one that connects. */
  setAircraft(info: AircraftInfo): void {
    this.aircraft = info;
    this.broadcast(info.message);
  }

  /** `SessionOptions.onState`. */
  onState = (state: SessionState): void => {
    this.sessionState = state;
    // A new flight starts its clock over: do not hold back its first snapshots.
    this.lastSentT = undefined;
    this.broadcast(sessionMessage(state, this.status));
  };

  /** From the firmware's MAVLink status. */
  setFirmwareStatus(status: FirmwareStatus): void {
    if (
      status.armed === this.status.armed &&
      status.mode === this.status.mode &&
      status.readyToArm === this.status.readyToArm &&
      status.text === this.status.text
    ) {
      return;
    }
    this.status = status;
    this.broadcast(sessionMessage(this.sessionState, status));
  }

  /** `SessionOptions.onFrame`: sends a snapshot when `STATE_INTERVAL_S` has passed. */
  onFrame = (truth: TruthState, frame: FirmwareFrame): void => {
    const last = this.lastSentT;
    // `truth.timeS < last`: the physics was reset by a firmware restart.
    if (last !== undefined && truth.timeS >= last && truth.timeS - last < STATE_INTERVAL_S - 1e-9) {
      return;
    }
    this.lastSentT = truth.timeS;
    const motors = (this.aircraft?.motorActuators ?? []).map((id) => frame.actuators[id] ?? 0);
    this.broadcast(stateMessage(truth, motors, this.o.realTimeFactor?.()), true);
  };

  private accept(ws: WebSocket): void {
    // A browser that connects now sees the aircraft and the session at once.
    if (this.aircraft !== undefined) ws.send(encodeMessage(this.aircraft.message));
    ws.send(encodeMessage(sessionMessage(this.sessionState, this.status)));
    let lastSeq = Number.NEGATIVE_INFINITY;
    ws.on("message", (data, isBinary) => {
      try {
        if (isBinary) throw new Error("binary messages are not part of protocol v1");
        const m = parseMessage(data.toString("utf8"));
        if (m.type === "reset" && this.o.onReset !== undefined) {
          this.o.onReset();
          return;
        }
        if (m.type !== "pilot") throw new Error(`a browser may not send "${m.type}" messages`);
        // Per connection, a stale message (reordered or repeated) is dropped.
        if (m.seq <= lastSeq) return;
        lastSeq = m.seq;
        this.lastPilotSeq = m.seq;
        this.pilotAtMs = this.nowMs();
        this.pilot = {
          roll: m.roll,
          pitch: m.pitch,
          yaw: m.yaw,
          throttle: m.throttle,
          buttons: m.buttons,
        };
      } catch (e) {
        this.o.onProtocolError?.(e instanceof Error ? e : new Error(String(e)));
      }
    });
  }

  /** Sequence number of the newest accepted pilot message (−∞ before any). */
  get pilotSeq(): number {
    return this.lastPilotSeq;
  }

  private broadcast(message: HostMessage, droppable = false): void {
    if (this.sockets.clients.size === 0) return;
    const text = encodeMessage(message);
    for (const ws of this.sockets.clients) {
      if (ws.readyState !== ws.OPEN) continue;
      if (droppable && ws.bufferedAmount > MAX_BUFFERED_BYTES) continue;
      ws.send(text);
    }
  }

  private serveFile(url: string, res: import("node:http").ServerResponse): void {
    const root = resolve(this.o.staticDir);
    let pathname: string;
    try {
      pathname = decodeURIComponent(new URL(url, "http://x").pathname);
    } catch {
      res.writeHead(400).end("bad request");
      return;
    }
    const file = resolve(join(root, normalize(pathname === "/" ? "/index.html" : pathname)));
    // Only files under the static directory.
    if (file !== root && !file.startsWith(root + sep)) {
      res.writeHead(403).end("forbidden");
      return;
    }
    let size: number;
    try {
      const s = statSync(file);
      if (!s.isFile()) throw new Error("not a file");
      size = s.size;
    } catch {
      res.writeHead(404, { "content-type": "text/plain" }).end("not found");
      return;
    }
    res.writeHead(200, {
      "content-type": MIME[extname(file)] ?? "application/octet-stream",
      "content-length": size,
      "cache-control": "no-cache",
    });
    const stream = createReadStream(file);
    // A file that vanishes after the stat must not crash the host.
    stream.on("error", () => res.destroy());
    stream.pipe(res);
  }
}
