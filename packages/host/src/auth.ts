// Remote access (#28): what the gateway needs to face the internet behind a reverse proxy that
// terminates HTTPS. One shared password, signed session cookies, a per-address login limiter with
// back-off, the client address behind a trusted proxy, the URL path prefix, and the security
// headers. The gateway (gateway.ts) does the HTTP; everything here is plain logic with an injected
// clock, so it is unit-tested without a server. Design notes: docs/07-architecture.md section 4,
// "Remote access".
import { createHmac, randomBytes, scryptSync, timingSafeEqual } from "node:crypto";
import { readFileSync, renameSync, writeFileSync } from "node:fs";
import { isIPv4, isIPv6 } from "node:net";

/** Shortest shared password the host accepts in remote mode, characters. */
export const MIN_PASSWORD_LENGTH = 12;
/** How long a login lasts, s: a long flying evening, not a week. */
export const SESSION_LIFETIME_S = 12 * 3600;
/** Name of the session cookie. */
export const SESSION_COOKIE = "drone_sim_session";

/** Failed logins per address before the lockout starts. */
export const FREE_FAILURES = 5;
/** First lockout, s; it doubles with each further failure ... */
export const LOCKOUT_BASE_S = 30;
/** ... up to this, s. */
export const LOCKOUT_MAX_S = 3600;
/** Fewest seconds between two login attempts of one address, failed or not. */
export const MIN_ATTEMPT_INTERVAL_S = 1;
/** An address's failures are forgotten after this long without an attempt, s. */
export const FAILURE_MEMORY_S = 24 * 3600;
/** Most addresses the limiter remembers; the stalest is dropped first. */
export const MAX_TRACKED_ADDRESSES = 10_000;

/** What remote mode is configured with (from the environment: `remoteConfigFromEnv`). */
export interface RemoteConfig {
  password: string;
  /** The one origin the browser may use, e.g. `https://example.com`: checked on the WebSocket and on POSTs. */
  origin: string;
  /** Header the reverse proxy sets to the client's address, e.g. `X-Forwarded-For`; unset: the socket's peer. */
  trustedProxyHeader?: string;
}

/**
 * Remote mode's settings from the environment, or an error naming what is missing: the host must
 * not start in remote mode without a password.
 *   DRONE_SIM_PASSWORD_FILE         a file holding the password (a Docker secret, for example), or
 *   DRONE_SIM_PASSWORD              the password itself
 *   DRONE_SIM_ORIGIN                the public origin, e.g. https://example.com
 *   DRONE_SIM_TRUSTED_PROXY_HEADER  optional, e.g. X-Forwarded-For
 */
export function remoteConfigFromEnv(
  env: Record<string, string | undefined>,
  readFile: (path: string) => string = (p) => readFileSync(p, "utf8"),
): RemoteConfig {
  let password: string | undefined;
  const file = env.DRONE_SIM_PASSWORD_FILE;
  if (file !== undefined && file !== "") {
    try {
      // One trailing line break is the file's, not the password's.
      password = readFile(file).replace(/\r?\n$/, "");
    } catch (e) {
      throw new Error(
        `remote mode: cannot read DRONE_SIM_PASSWORD_FILE: ${e instanceof Error ? e.message : String(e)}`,
      );
    }
  } else {
    password = env.DRONE_SIM_PASSWORD;
  }
  if (password === undefined || password === "") {
    throw new Error(
      "remote mode needs a password: set DRONE_SIM_PASSWORD_FILE (preferred) or DRONE_SIM_PASSWORD",
    );
  }
  if ([...password].length < MIN_PASSWORD_LENGTH) {
    throw new Error(
      `remote mode: the password must have at least ${MIN_PASSWORD_LENGTH} characters`,
    );
  }
  const origin = parseOrigin(env.DRONE_SIM_ORIGIN);
  const header = env.DRONE_SIM_TRUSTED_PROXY_HEADER?.trim();
  if (header !== undefined && header !== "" && !/^[A-Za-z0-9-]+$/.test(header)) {
    throw new Error(`remote mode: DRONE_SIM_TRUSTED_PROXY_HEADER is not a header name: ${header}`);
  }
  return {
    password,
    origin,
    ...(header === undefined || header === "" ? {} : { trustedProxyHeader: header }),
  };
}

/** `https://example.com` (scheme, host, optional port; no path), normalised; throws otherwise. */
export function parseOrigin(text: string | undefined): string {
  if (text === undefined || text === "") {
    throw new Error(
      "remote mode needs DRONE_SIM_ORIGIN, the public origin, e.g. https://example.com",
    );
  }
  let url: URL;
  try {
    url = new URL(text);
  } catch {
    throw new Error(`remote mode: DRONE_SIM_ORIGIN is not a URL: ${text}`);
  }
  if (
    (url.protocol !== "https:" && url.protocol !== "http:") ||
    url.username !== "" ||
    url.password !== "" ||
    url.pathname !== "/" ||
    url.search !== "" ||
    url.hash !== ""
  ) {
    throw new Error(`remote mode: DRONE_SIM_ORIGIN must be scheme and host only: ${text}`);
  }
  return url.origin;
}

/**
 * A URL path prefix such as `/sim/`: starts and ends with `/`, plain segments only. Empty or
 * undefined means `/`.
 */
export function normalizeBasePath(text: string | undefined): string {
  if (text === undefined || text === "" || text === "/") return "/";
  const trimmed = text.replace(/^\/+|\/+$/g, "");
  for (const segment of trimmed.split("/")) {
    if (!/^[A-Za-z0-9._~-]+$/.test(segment) || segment === "." || segment === "..") {
      throw new Error(`not a URL path prefix: ${text}`);
    }
  }
  return `/${trimmed}/`;
}

/** A login, as the session cookie carries it. */
export interface SessionInfo {
  /** Random id, also what a logout revokes. */
  id: string;
  /** When it ends, ms since the epoch. */
  expiresAtMs: number;
}

/**
 * The shared password and the session cookies. The cookie is `v1.<expiry s>.<id>.<HMAC-SHA256>`,
 * signed with a key derived from the password (scrypt), so a login survives the host's restart
 * on every reset (scripts/fly.sh) and a new password ends every login. Logouts (revoked ids) are
 * kept in `revokedFile` if one is given, so a restart does not bring a logged-out cookie back;
 * without one, only until the host restarts. The browser deletes the cookie as well.
 */
export class Auth {
  private readonly signingKey: Buffer;
  /** Random per process: the password check compares two MACs of equal length. */
  private readonly compareKey = randomBytes(32);
  private readonly passwordMac: Buffer;
  /** Revoked session ids and their expiry (ms). */
  private readonly revoked = new Map<string, number>();
  readonly limiter: LoginLimiter;

  constructor(
    password: string,
    private readonly now: () => number = Date.now,
    private readonly revokedFile?: string,
  ) {
    if (revokedFile !== undefined) {
      // A missing or unreadable file is an empty list: the first logout writes it.
      try {
        const stored = JSON.parse(readFileSync(revokedFile, "utf8")) as unknown;
        if (stored !== null && typeof stored === "object") {
          for (const [id, until] of Object.entries(stored)) {
            if (typeof until === "number") this.revoked.set(id, until);
          }
        }
      } catch {
        // Nothing revoked yet.
      }
    }
    // scrypt (RFC 7914) with a fixed salt: a key that depends on the password only. N = 2^14,
    // r = 8: 16 MB and tens of ms, once per start.
    this.signingKey = scryptSync(password, "drone-sim session key v1", 32, {
      N: 2 ** 14,
      r: 8,
      p: 1,
    });
    this.passwordMac = this.mac(password);
    this.limiter = new LoginLimiter(now);
  }

  private mac(text: string): Buffer {
    return createHmac("sha256", this.compareKey).update(text, "utf8").digest();
  }

  /** Constant time in the guess: both sides are MACs of 32 bytes. */
  checkPassword(guess: string): boolean {
    return timingSafeEqual(this.mac(guess), this.passwordMac);
  }

  private sign(payload: string): string {
    return createHmac("sha256", this.signingKey).update(payload, "utf8").digest("base64url");
  }

  /** A new login: the cookie's value and what it stands for. */
  issue(): { token: string; session: SessionInfo } {
    const id = randomBytes(18).toString("base64url");
    const expiresS = Math.floor(this.now() / 1000) + SESSION_LIFETIME_S;
    const payload = `v1.${expiresS}.${id}`;
    return {
      token: `${payload}.${this.sign(payload)}`,
      session: { id, expiresAtMs: expiresS * 1000 },
    };
  }

  /** The login a cookie value stands for, or undefined: forged, expired, revoked or malformed. */
  verify(token: string | undefined): SessionInfo | undefined {
    if (token === undefined || token.length > 200) return undefined;
    const parts = token.split(".");
    if (parts.length !== 4 || parts[0] !== "v1") return undefined;
    const [, expires, id, signature] = parts as [string, string, string, string];
    if (!/^\d{1,12}$/.test(expires) || !/^[A-Za-z0-9_-]{1,64}$/.test(id)) return undefined;
    const expected = Buffer.from(this.sign(`v1.${expires}.${id}`), "base64url");
    const given = Buffer.from(signature, "base64url");
    if (given.length !== expected.length || !timingSafeEqual(given, expected)) return undefined;
    const session = { id, expiresAtMs: Number(expires) * 1000 };
    return this.isValid(session) ? session : undefined;
  }

  /** Whether a login is still good: not expired, not logged out. */
  isValid(session: SessionInfo): boolean {
    return session.expiresAtMs > this.now() && !this.revoked.has(session.id);
  }

  /** Logout: the session's cookie is no longer accepted. */
  revoke(session: SessionInfo): void {
    const now = this.now();
    for (const [id, until] of this.revoked) if (until <= now) this.revoked.delete(id);
    this.revoked.set(session.id, session.expiresAtMs);
    if (this.revokedFile !== undefined) {
      // Written whole and renamed, so a crash leaves the old list or the new one.
      const tmp = `${this.revokedFile}.tmp`;
      writeFileSync(tmp, JSON.stringify(Object.fromEntries(this.revoked)), { mode: 0o600 });
      renameSync(tmp, this.revokedFile);
    }
  }
}

/** Whether a login attempt may go ahead now, and if not, for how long the address must wait. */
export type LimiterVerdict = { allowed: true } | { allowed: false; retryAfterS: number };

interface AddressRecord {
  failures: number;
  lastAttemptMs: number;
  lockedUntilMs: number;
}

/**
 * Login rate limiting per client address: one attempt per `MIN_ATTEMPT_INTERVAL_S`, and after
 * `FREE_FAILURES` failed ones a lockout of `LOCKOUT_BASE_S`, doubling with each further failure up
 * to `LOCKOUT_MAX_S`. A successful login clears the address. IPv6 addresses count per /64, the
 * block one subscriber usually gets.
 */
export class LoginLimiter {
  private readonly records = new Map<string, AddressRecord>();

  constructor(private readonly now: () => number = Date.now) {}

  /** Call before checking a password; an allowed attempt counts towards the rate limit. */
  attempt(address: string): LimiterVerdict {
    const now = this.now();
    const key = addressKey(address);
    const r = this.records.get(key);
    if (r !== undefined && now - r.lastAttemptMs > FAILURE_MEMORY_S * 1000) {
      this.records.delete(key);
    } else if (r !== undefined) {
      const waitMs = Math.max(
        r.lockedUntilMs - now,
        r.lastAttemptMs + MIN_ATTEMPT_INTERVAL_S * 1000 - now,
      );
      if (waitMs > 0) return { allowed: false, retryAfterS: Math.ceil(waitMs / 1000) };
      r.lastAttemptMs = now;
      // Most recently used last: the stalest is evicted first.
      this.records.delete(key);
      this.records.set(key, r);
      return { allowed: true };
    }
    this.records.set(key, { failures: 0, lastAttemptMs: now, lockedUntilMs: 0 });
    while (this.records.size > MAX_TRACKED_ADDRESSES) {
      const stalest = this.records.keys().next().value as string;
      this.records.delete(stalest);
    }
    return { allowed: true };
  }

  /**
   * Counts a failure. The gateway calls it for every admitted attempt before the password is read,
   * and `succeed` clears it if the password was right. Returns the lockout it starts, s (0: none yet).
   */
  fail(address: string): number {
    const now = this.now();
    const key = addressKey(address);
    const r = this.records.get(key) ?? { failures: 0, lastAttemptMs: now, lockedUntilMs: 0 };
    r.failures++;
    let lockS = 0;
    if (r.failures >= FREE_FAILURES) {
      lockS = Math.min(LOCKOUT_MAX_S, LOCKOUT_BASE_S * 2 ** (r.failures - FREE_FAILURES));
      r.lockedUntilMs = now + lockS * 1000;
    }
    this.records.set(key, r);
    return lockS;
  }

  /** The attempt had the right password. */
  succeed(address: string): void {
    this.records.delete(addressKey(address));
  }

  /** Number of addresses remembered (for tests). */
  get size(): number {
    return this.records.size;
  }
}

/** What the limiter counts by: IPv4 as is, IPv6 by its /64, IPv4-mapped IPv6 as IPv4. */
export function addressKey(address: string): string {
  const a = address.trim().toLowerCase();
  const mapped = /^::ffff:(\d+\.\d+\.\d+\.\d+)$/.exec(a);
  if (mapped !== null) return mapped[1] as string;
  if (isIPv4(a)) return a;
  if (isIPv6(a)) return `${expandIPv6(a).slice(0, 4).join(":")}::/64`;
  return a;
}

function expandIPv6(a: string): string[] {
  const [head, tail] = a.includes("::") ? (a.split("::") as [string, string]) : [a, undefined];
  const left = head === "" ? [] : head.split(":");
  const right = tail === undefined || tail === "" ? [] : tail.split(":");
  const zeros = tail === undefined ? [] : Array(8 - left.length - right.length).fill("0");
  return [...left, ...zeros, ...right].map((h) => h.replace(/^0+(?=.)/, ""));
}

/**
 * The client's address: the trusted proxy header's last entry (the one the proxy itself added) if
 * the header is configured and present, else the socket's peer.
 */
export function clientAddress(
  headers: Record<string, string | string[] | undefined>,
  peer: string | undefined,
  trustedProxyHeader: string | undefined,
): string {
  if (trustedProxyHeader !== undefined) {
    const raw = headers[trustedProxyHeader.toLowerCase()];
    const value = Array.isArray(raw) ? raw.join(",") : raw;
    const last = value
      ?.split(",")
      .map((s) => s.trim())
      .filter((s) => s !== "")
      .at(-1);
    if (last !== undefined) return last;
  }
  return peer ?? "unknown";
}

/** One cookie's value from a `Cookie` header, or undefined. */
export function readCookie(header: string | undefined, name: string): string | undefined {
  if (header === undefined) return undefined;
  for (const part of header.split(";")) {
    const eq = part.indexOf("=");
    if (eq < 0) continue;
    if (part.slice(0, eq).trim() === name) return part.slice(eq + 1).trim();
  }
  return undefined;
}

/** The `Set-Cookie` value for a login (`maxAgeS` > 0) or for a logout (0: delete it). */
export function sessionCookie(value: string, path: string, maxAgeS: number): string {
  return `${SESSION_COOKIE}=${value}; Path=${path}; Max-Age=${maxAgeS}; HttpOnly; Secure; SameSite=Strict`;
}

/**
 * The page's Content-Security-Policy: scripts, styles and connections from this origin only, no
 * inline scripts or styles, no frames, no plugins. `img-src data:` is the empty favicon.
 */
export const CONTENT_SECURITY_POLICY = [
  "default-src 'none'",
  "script-src 'self'",
  "style-src 'self'",
  "img-src 'self' data:",
  "connect-src 'self'",
  "font-src 'self'",
  "manifest-src 'self'",
  "base-uri 'none'",
  "form-action 'self'",
  "frame-ancestors 'none'",
].join("; ");

/**
 * Headers on every response. Strict-Transport-Security only in remote mode: locally the page is
 * plain HTTP on 127.0.0.1. Referrer-Policy is `same-origin`, not `no-referrer`: with the latter
 * browsers send `Origin: null` on form posts, and the login checks the origin.
 */
export function securityHeaders(remote: boolean): Record<string, string> {
  return {
    "content-security-policy": CONTENT_SECURITY_POLICY,
    "x-content-type-options": "nosniff",
    "x-frame-options": "DENY",
    "referrer-policy": "same-origin",
    "cross-origin-opener-policy": "same-origin",
    "cross-origin-resource-policy": "same-origin",
    "permissions-policy":
      "camera=(), microphone=(), geolocation=(), payment=(), usb=(), fullscreen=(self), gamepad=(self), screen-wake-lock=(self)",
    ...(remote ? { "strict-transport-security": "max-age=31536000" } : {}),
  };
}

const escapeHtml = (s: string): string =>
  s.replace(
    /[&<>"']/g,
    (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" })[c] as string,
  );

/** The login page; its URLs are relative, so it works under any path prefix. */
export function loginPage(message?: string): string {
  return `<!doctype html>
<html lang="en">
  <head>
    <meta charset="utf-8" />
    <meta name="viewport" content="width=device-width, initial-scale=1" />
    <link rel="icon" href="data:," />
    <link rel="stylesheet" href="login.css" />
    <title>Drone simulator: log in</title>
  </head>
  <body>
    <main>
      <h1>Drone simulator</h1>
      <form method="post" action="login">
        <label for="password">Password</label>
        <input id="password" name="password" type="password" autocomplete="current-password" required autofocus />
        <button type="submit">Log in</button>
      </form>
      ${message === undefined ? "" : `<p id="message" role="alert">${escapeHtml(message)}</p>`}
    </main>
  </body>
</html>
`;
}

/** The login page's style: system colours only (docs/09-art-direction.md keeps the palette in the web app). */
export const LOGIN_CSS = `html { color-scheme: light dark; }
body { margin: 0; min-height: 100vh; display: grid; place-items: center; background: Canvas; color: CanvasText;
  font: 600 16px/1.4 ui-rounded, system-ui, sans-serif; }
main { width: min(90vw, 340px); }
h1 { font-size: 24px; margin: 0 0 16px; }
form { display: grid; gap: 10px; }
input, button { font: inherit; padding: 10px 12px; border-radius: 12px; border: 2px solid CanvasText; }
button { cursor: pointer; background: ButtonFace; color: ButtonText; }
#message { margin-top: 14px; }
`;
