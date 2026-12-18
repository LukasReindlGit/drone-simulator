// The gateway (docs/07-architecture.md sections 3 and 4): HTTP for the web app's static files and
// one WebSocket (`/ws`) for protocol v1. It publishes what the session reports (state snapshots at
// about 60 Hz of simulation time, session changes, the aircraft) and keeps the latest pilot input
// of the browser. It knows the session only through the callbacks below, and nothing about the
// physics internals.
//
// Remote mode (#28, `GatewayOptions.remote`): every route and the WebSocket need a login (auth.ts),
// the WebSocket and the login's POST must come from the configured origin, and one browser flies
// at a time. Security headers and the URL path prefix apply in both modes.
import { createReadStream, statSync } from "node:fs";
import {
  createServer,
  type IncomingMessage,
  type Server,
  type ServerResponse,
  STATUS_CODES,
} from "node:http";
import type { AddressInfo } from "node:net";
import { extname, join, normalize, resolve, sep } from "node:path";
import type { Duplex } from "node:stream";
import type { SimModel, Skeleton } from "@drone-sim/design";
import type { FirmwareFrame } from "@drone-sim/firmware-ardupilot";
import type { TruthState } from "@drone-sim/physics";
import {
  type AeroInfo,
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
import {
  type Auth,
  clientAddress,
  LOGIN_CSS,
  loginPage,
  normalizeBasePath,
  readCookie,
  SESSION_COOKIE,
  SESSION_LIFETIME_S,
  type SessionInfo,
  securityHeaders,
  sessionCookie,
} from "./auth.js";
import type { SessionState } from "./session.js";

/**
 * WebSocket close code: a newer login took over the flight (remote mode allows one browser; a
 * reload, another tab or another device with the password); this one ends. 4000-4999 are for
 * applications (RFC 6455 section 7.4.2). 4000 was "busy" before #32 and is not used any more.
 */
export const CLOSE_REPLACED = 4001;
/** WebSocket close code: the login ran out or logged out; the page goes to the login. */
export const CLOSE_LOGGED_OUT = 4002;
/** What the page that a newer login replaced is told. */
export const REPLACED_REASON = "This login flies in another window now.";

/** A login form is a few dozen bytes; anything much larger is not one. */
const MAX_LOGIN_BODY_BYTES = 2048;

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
  /**
   * For each of the message's `flaps` (#35): its actuator and its index in the model's flaps
   * (`TruthState.flapDeflectionsRad`), -1 for a flap without a servo (it stays at neutral).
   */
  flaps: { actuator: string; modelIndex: number }[];
}

/** `aero`: which aero bake the flight uses (#15), for the browser to show; left out if unknown. */
export function describeAircraft(
  name: string,
  skeleton: Skeleton,
  model: SimModel,
  aero?: AeroInfo,
): AircraftInfo {
  const slots = skeleton.slots.filter((s) => s.kind === "motor");
  return {
    motorActuators: slots.map((s) => s.actuatorId),
    flaps: (skeleton.flaps ?? []).map((f) => ({
      actuator: f.actuatorId,
      modelIndex: (model.flaps ?? []).findIndex((m) => m.actuatorId === f.actuatorId),
    })),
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
      motors: slots.map((s) => {
        const d = model.rotors.find((r) => r.actuatorId === s.actuatorId)?.propDiameterM;
        return {
          id: s.id,
          pos: s.positionBody,
          axis: s.thrustAxisBody,
          spin: s.spin,
          ...(d === undefined ? {} : { prop_diameter: d }),
        };
      }),
      ...(skeleton.fuselage === undefined
        ? {}
        : {
            fuselage: {
              nose: skeleton.fuselage.noseBody,
              tail: skeleton.fuselage.tailBody,
              diameter: skeleton.fuselage.diameterM,
            },
          }),
      ...(skeleton.flaps === undefined
        ? {}
        : {
            flaps: skeleton.flaps.map((f) => ({
              id: f.id,
              wing: f.wingId,
              root_le: f.rootLeadingEdge,
              root_te: f.rootTrailingEdge,
              tip_le: f.tipLeadingEdge,
              tip_te: f.tipTrailingEdge,
            })),
          }),
      ...(aero === undefined ? {} : { aero }),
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

/**
 * The state message. `flaps` (#35): the aircraft's flaps in the order of its aircraft message,
 * with the servo command each gets and its index in the truth's deflections (-1: no servo);
 * left out or empty for an aircraft without flaps.
 */
export function stateMessage(
  truth: TruthState,
  motors: number[],
  rtf: number | undefined,
  flaps: { command: number; modelIndex: number }[] = [],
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
    ...(flaps.length > 0 && {
      flap_commands: flaps.map((f) => f.command),
      flap_angles: flaps.map((f) => truth.flapDeflectionsRad?.[f.modelIndex] ?? 0),
    }),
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
  /** URL path prefix the app is served under, e.g. `/sim/` behind a reverse proxy. Default `/`. */
  basePath?: string;
  /** Remote mode (#28): login, origin check, one browser at a time. Default: off (local use). */
  remote?: RemoteAccess;
  /** Interval of the WebSocket pings, ms: a browser that misses one is dropped. Default 5000. */
  heartbeatMs?: number;
  /** Failed logins, lockouts, refused connections: one line each, for the operator's log. */
  onSecurityEvent?: (line: string) => void;
}

/** What remote mode needs (auth.ts: `remoteConfigFromEnv`, `Auth`). */
export interface RemoteAccess {
  auth: Auth;
  /** The public origin, e.g. `https://example.com`: the WebSocket and the POSTs must come from it. */
  origin: string;
  /** Header the reverse proxy sets to the client's address; unset: the socket's peer. */
  trustedProxyHeader?: string;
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
  /** `/` or a prefix such as `/sim/`. */
  readonly basePath: string;
  /** The login each connection was opened with (remote mode). */
  private readonly logins = new WeakMap<WebSocket, SessionInfo>();
  /** Connections that answered the last ping. */
  private readonly alive = new WeakSet<WebSocket>();
  private heartbeat: NodeJS.Timeout | undefined;

  constructor(private readonly o: GatewayOptions) {
    this.basePath = normalizeBasePath(o.basePath);
    this.server = createServer((req, res) => this.handle(req, res));
    // A client that dawdles over its request is cut off.
    this.server.requestTimeout = 30_000;
    this.server.on("upgrade", (req, socket, head) => this.upgrade(req, socket, head));
  }

  private upgrade(req: IncomingMessage, socket: Duplex, head: Buffer): void {
    socket.on("error", () => socket.destroy());
    if (pathOf(req.url) !== `${this.basePath}ws`) {
      refuseUpgrade(socket, 404);
      return;
    }
    let login: SessionInfo | undefined;
    const remote = this.o.remote;
    if (remote !== undefined) {
      // A page of another site may open a WebSocket here, and the browser would send the cookie
      // (SameSite does not cover every case): the origin decides.
      if (req.headers.origin !== remote.origin) {
        this.o.onSecurityEvent?.(
          `refused a WebSocket from origin ${JSON.stringify(req.headers.origin ?? null)} (${this.address(req)})`,
        );
        refuseUpgrade(socket, 403);
        return;
      }
      login = remote.auth.verify(readCookie(req.headers.cookie, SESSION_COOKIE));
      if (login === undefined) {
        refuseUpgrade(socket, 401);
        return;
      }
    }
    this.sockets.handleUpgrade(req, socket, head, (ws) => this.accept(ws, login));
  }

  private address(req: IncomingMessage): string {
    return clientAddress(req.headers, req.socket.remoteAddress, this.o.remote?.trustedProxyHeader);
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
    // A browser that vanished without closing (a phone that went to sleep) is dropped, so it does
    // not hold the one pilot's place in remote mode.
    // A login that ran out ends its connection too.
    this.heartbeat = setInterval(() => {
      this.closeEndedLogins();
      for (const ws of this.sockets.clients) {
        if (!this.alive.has(ws)) {
          ws.terminate();
          continue;
        }
        this.alive.delete(ws);
        ws.ping();
      }
    }, this.o.heartbeatMs ?? 5000);
    this.heartbeat.unref();
    return { port, url: `http://${this.o.host ?? "127.0.0.1"}:${port}${this.basePath}` };
  }

  /** Closes every connection whose login expired or logged out. */
  private closeEndedLogins(): void {
    const auth = this.o.remote?.auth;
    if (auth === undefined) return;
    for (const ws of this.sockets.clients) {
      const login = this.logins.get(ws);
      if (login !== undefined && ws.readyState === ws.OPEN && !auth.isValid(login)) {
        ws.close(CLOSE_LOGGED_OUT, "Logged out.");
      }
    }
  }

  async close(): Promise<void> {
    clearInterval(this.heartbeat);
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
    const flaps = (this.aircraft?.flaps ?? []).map((f) => ({
      command: frame.actuators[f.actuator] ?? 0,
      modelIndex: f.modelIndex,
    }));
    this.broadcast(stateMessage(truth, motors, this.o.realTimeFactor?.(), flaps), true);
  };

  private accept(ws: WebSocket, login: SessionInfo | undefined): void {
    this.alive.add(ws);
    ws.on("pong", () => this.alive.add(ws));
    if (login !== undefined) {
      // Remote mode: one browser flies, and the newest authenticated connection is the pilot. One
      // shared password means every login is the owner, so a new login takes over from an older
      // one (a second device, a reload, the phone back from sleep) and the old page is told. A
      // stranger without the password never gets here: the upgrade is refused before `accept`.
      for (const other of this.sockets.clients) {
        if (other === ws || other.readyState !== other.OPEN) continue;
        if (this.logins.has(other)) {
          this.o.onSecurityEvent?.("a new login took over the flight from an older one");
          other.close(CLOSE_REPLACED, REPLACED_REASON);
        }
      }
      this.logins.set(ws, login);
    }
    // A browser that connects now sees the aircraft and the session at once.
    if (this.aircraft !== undefined) ws.send(encodeMessage(this.aircraft.message));
    ws.send(encodeMessage(sessionMessage(this.sessionState, this.status)));
    let lastSeq = Number.NEGATIVE_INFINITY;
    ws.on("message", (data, isBinary) => {
      // A connection that is being closed (replaced by a newer one) no longer flies.
      if (ws.readyState !== ws.OPEN) return;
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

  private handle(req: IncomingMessage, res: ServerResponse): void {
    for (const [name, value] of Object.entries(securityHeaders(this.o.remote !== undefined))) {
      res.setHeader(name, value);
    }
    let pathname: string;
    try {
      pathname = decodeURIComponent(new URL(req.url ?? "/", "http://x").pathname);
    } catch {
      text(res, 400, "bad request");
      return;
    }
    const base = this.basePath;
    if (base !== "/" && pathname === base.slice(0, -1)) {
      res.writeHead(308, { location: base }).end();
      return;
    }
    if (!pathname.startsWith(base)) {
      text(res, 404, "not found");
      return;
    }
    // The path below the prefix: "" for the page itself.
    const rest = pathname.slice(base.length);
    if (this.o.remote !== undefined && this.handleRemote(this.o.remote, rest, req, res)) return;
    if (req.method !== "GET" && req.method !== "HEAD") {
      res.setHeader("allow", "GET, HEAD");
      text(res, 405, "method not allowed");
      return;
    }
    if (rest === "auth") {
      // Locally there is no login (and so no logout button on the page).
      res.writeHead(200, { "content-type": "application/json", "cache-control": "no-store" });
      res.end(req.method === "HEAD" ? undefined : JSON.stringify({ remote: false }));
      return;
    }
    this.serveFile(rest, req.method === "HEAD", res);
  }

  /**
   * Remote mode's routes (`login`, `login.css`, `logout`, `auth`) and the login check in front of
   * everything else. Returns true if the request was answered here.
   */
  private handleRemote(
    remote: RemoteAccess,
    rest: string,
    req: IncomingMessage,
    res: ServerResponse,
  ): boolean {
    const method = req.method ?? "GET";
    const read = method === "GET" || method === "HEAD";
    const login = remote.auth.verify(readCookie(req.headers.cookie, SESSION_COOKIE));
    if (rest === "login.css" && read) {
      res.writeHead(200, {
        "content-type": "text/css; charset=utf-8",
        "cache-control": "no-cache",
      });
      res.end(method === "HEAD" ? undefined : LOGIN_CSS);
      return true;
    }
    if (rest === "login") {
      if (read && login !== undefined) {
        res.writeHead(303, { location: this.basePath, "cache-control": "no-store" }).end();
      } else if (read) {
        page(res, 200, loginPage());
      } else if (method === "POST") {
        this.login(remote, req, res);
      } else {
        res.setHeader("allow", "GET, HEAD, POST");
        text(res, 405, "method not allowed");
      }
      return true;
    }
    if (rest === "logout") {
      if (method !== "POST") {
        res.setHeader("allow", "POST");
        text(res, 405, "method not allowed");
      } else if (req.headers.origin !== remote.origin) {
        text(res, 403, "wrong origin");
      } else {
        if (login !== undefined) {
          remote.auth.revoke(login);
          this.closeEndedLogins();
        }
        res.setHeader("set-cookie", sessionCookie("", this.basePath, 0));
        res.writeHead(303, { location: `${this.basePath}login`, "cache-control": "no-store" });
        res.end();
      }
      return true;
    }
    if (login === undefined) {
      // The page itself sends a person to the login; anything else is simply refused.
      if (read && (rest === "" || rest === "index.html")) {
        res.writeHead(303, { location: `${this.basePath}login`, "cache-control": "no-store" });
        res.end();
      } else {
        text(res, 401, "log in first");
      }
      return true;
    }
    if (rest === "auth" && read) {
      // The page asks this to show its logout button.
      res.writeHead(200, { "content-type": "application/json", "cache-control": "no-store" });
      res.end(method === "HEAD" ? undefined : JSON.stringify({ remote: true }));
      return true;
    }
    return false;
  }

  private login(remote: RemoteAccess, req: IncomingMessage, res: ServerResponse): void {
    if (req.headers.origin !== remote.origin) {
      req.resume();
      text(res, 403, "wrong origin");
      return;
    }
    const address = this.address(req);
    const verdict = remote.auth.limiter.attempt(address);
    if (!verdict.allowed) {
      req.resume();
      res.setHeader("retry-after", String(verdict.retryAfterS));
      page(res, 429, loginPage(`Too many attempts. Try again in ${verdict.retryAfterS} s.`));
      return;
    }
    // Counted as a failure now, before the body arrives, and cleared if the password is right:
    // many slow requests started a second apart cannot slip past the lockout together.
    const lockS = remote.auth.limiter.fail(address);
    const type = req.headers["content-type"]?.split(";")[0]?.trim().toLowerCase();
    if (type !== "application/x-www-form-urlencoded") {
      req.resume();
      text(res, 415, "a login is a form");
      return;
    }
    readBody(req, MAX_LOGIN_BODY_BYTES).then(
      (body) => {
        const password = new URLSearchParams(body).get("password") ?? "";
        if (!remote.auth.checkPassword(password)) {
          this.o.onSecurityEvent?.(
            `failed login from ${address}${lockS > 0 ? `: locked out for ${lockS} s` : ""}`,
          );
          page(
            res,
            401,
            loginPage(lockS > 0 ? `Wrong password. Try again in ${lockS} s.` : "Wrong password."),
          );
          return;
        }
        remote.auth.limiter.succeed(address);
        const { token } = remote.auth.issue();
        this.o.onSecurityEvent?.(`login from ${address}`);
        res.setHeader("set-cookie", sessionCookie(token, this.basePath, SESSION_LIFETIME_S));
        res.writeHead(303, { location: this.basePath, "cache-control": "no-store" }).end();
      },
      () => {
        // The rest of the body is drained and dropped (readBody); then the connection ends.
        res.setHeader("connection", "close");
        text(res, 413, "too large");
      },
    );
  }

  private serveFile(rest: string, head: boolean, res: ServerResponse): void {
    const root = resolve(this.o.staticDir);
    const file = resolve(join(root, normalize(rest === "" ? "/index.html" : `/${rest}`)));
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
      text(res, 404, "not found");
      return;
    }
    res.writeHead(200, {
      "content-type": MIME[extname(file)] ?? "application/octet-stream",
      "content-length": size,
      "cache-control": "no-cache",
    });
    if (head) {
      res.end();
      return;
    }
    const stream = createReadStream(file);
    // A file that vanishes after the stat must not crash the host.
    stream.on("error", () => res.destroy());
    stream.pipe(res);
  }
}

function pathOf(url: string | undefined): string | undefined {
  try {
    return new URL(url ?? "/", "http://x").pathname;
  } catch {
    return undefined;
  }
}

function text(res: ServerResponse, status: number, body: string): void {
  res.writeHead(status, {
    "content-type": "text/plain; charset=utf-8",
    "cache-control": "no-store",
  });
  res.end(body);
}

function page(res: ServerResponse, status: number, html: string): void {
  res.writeHead(status, {
    "content-type": "text/html; charset=utf-8",
    "cache-control": "no-store",
  });
  res.end(html);
}

/** Answers a refused WebSocket upgrade with a plain HTTP status and closes the connection. */
function refuseUpgrade(socket: Duplex, status: number): void {
  socket.end(
    `HTTP/1.1 ${status} ${STATUS_CODES[status] ?? ""}\r\nConnection: close\r\nContent-Length: 0\r\n\r\n`,
  );
}

/** The request's body as text, rejected once it exceeds `limit` bytes. */
function readBody(req: IncomingMessage, limit: number): Promise<string> {
  return new Promise((resolveBody, reject) => {
    const chunks: Buffer[] = [];
    let size = 0;
    req.on("data", (chunk: Buffer) => {
      size += chunk.length;
      if (size > limit) {
        // Only once; later chunks are drained and dropped.
        if (chunks.length > 0) chunks.length = 0;
        reject(new Error("body too large"));
        return;
      }
      chunks.push(chunk);
    });
    req.on("end", () => resolveBody(Buffer.concat(chunks).toString("utf8")));
    req.on("error", reject);
  });
}
