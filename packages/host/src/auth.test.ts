import { mkdtempSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { describe, expect, test } from "vitest";
import {
  Auth,
  addressKey,
  CONTENT_SECURITY_POLICY,
  clientAddress,
  FAILURE_MEMORY_S,
  FREE_FAILURES,
  LOCKOUT_BASE_S,
  LOCKOUT_MAX_S,
  LoginLimiter,
  loginPage,
  normalizeBasePath,
  parseOrigin,
  readCookie,
  remoteConfigFromEnv,
  SESSION_LIFETIME_S,
  securityHeaders,
  sessionCookie,
} from "./auth.js";

const PASSWORD = "correct horse battery";
const ORIGIN = "https://example.com";

describe("remote mode's configuration", () => {
  test("refuses to start without a password, or with a short one", () => {
    expect(() => remoteConfigFromEnv({ DRONE_SIM_ORIGIN: ORIGIN })).toThrow(/needs a password/);
    expect(() => remoteConfigFromEnv({ DRONE_SIM_PASSWORD: "", DRONE_SIM_ORIGIN: ORIGIN })).toThrow(
      /needs a password/,
    );
    expect(() =>
      remoteConfigFromEnv({ DRONE_SIM_PASSWORD: "elevenchars", DRONE_SIM_ORIGIN: ORIGIN }),
    ).toThrow(/at least 12 characters/);
  });

  test("reads the password from a file (one trailing line break dropped) before the variable", () => {
    const files: Record<string, string> = { "/run/secrets/pw": `${PASSWORD}\n` };
    const read = (p: string) => {
      const text = files[p];
      if (text === undefined) throw new Error(`ENOENT: ${p}`);
      return text;
    };
    const config = remoteConfigFromEnv(
      {
        DRONE_SIM_PASSWORD_FILE: "/run/secrets/pw",
        DRONE_SIM_PASSWORD: "ignored-because-of-the-file",
        DRONE_SIM_ORIGIN: ORIGIN,
      },
      read,
    );
    expect(config.password).toBe(PASSWORD);
    expect(() =>
      remoteConfigFromEnv({ DRONE_SIM_PASSWORD_FILE: "/missing", DRONE_SIM_ORIGIN: ORIGIN }, read),
    ).toThrow(/cannot read DRONE_SIM_PASSWORD_FILE/);
  });

  test("needs the public origin; the proxy header is optional and must be a header name", () => {
    expect(() => remoteConfigFromEnv({ DRONE_SIM_PASSWORD: PASSWORD })).toThrow(/DRONE_SIM_ORIGIN/);
    const plain = remoteConfigFromEnv({ DRONE_SIM_PASSWORD: PASSWORD, DRONE_SIM_ORIGIN: ORIGIN });
    expect(plain).toEqual({ password: PASSWORD, origin: ORIGIN });
    const proxied = remoteConfigFromEnv({
      DRONE_SIM_PASSWORD: PASSWORD,
      DRONE_SIM_ORIGIN: ORIGIN,
      DRONE_SIM_TRUSTED_PROXY_HEADER: "X-Forwarded-For",
    });
    expect(proxied.trustedProxyHeader).toBe("X-Forwarded-For");
    expect(() =>
      remoteConfigFromEnv({
        DRONE_SIM_PASSWORD: PASSWORD,
        DRONE_SIM_ORIGIN: ORIGIN,
        DRONE_SIM_TRUSTED_PROXY_HEADER: "X-Forwarded-For: 1.2.3.4",
      }),
    ).toThrow(/not a header name/);
  });

  test("an origin is scheme and host (and port) only", () => {
    expect(parseOrigin("https://example.com")).toBe("https://example.com");
    expect(parseOrigin("https://example.com/")).toBe("https://example.com");
    expect(parseOrigin("http://127.0.0.1:8766")).toBe("http://127.0.0.1:8766");
    expect(() => parseOrigin("https://example.com/sim/")).toThrow(/scheme and host only/);
    expect(() => parseOrigin("example.com")).toThrow();
    expect(() => parseOrigin("ftp://example.com")).toThrow(/scheme and host only/);
  });

  test("a path prefix starts and ends with a slash and has plain segments", () => {
    expect(normalizeBasePath(undefined)).toBe("/");
    expect(normalizeBasePath("")).toBe("/");
    expect(normalizeBasePath("/")).toBe("/");
    expect(normalizeBasePath("sim")).toBe("/sim/");
    expect(normalizeBasePath("/sim")).toBe("/sim/");
    expect(normalizeBasePath("/apps/sim/")).toBe("/apps/sim/");
    expect(() => normalizeBasePath("/../etc/")).toThrow();
    expect(() => normalizeBasePath("/a b/")).toThrow();
    expect(() => normalizeBasePath("/a//b/")).toThrow();
  });
});

describe("Auth: password and session cookie", () => {
  test("the password check accepts the password only", () => {
    const auth = new Auth(PASSWORD);
    expect(auth.checkPassword(PASSWORD)).toBe(true);
    expect(auth.checkPassword("")).toBe(false);
    expect(auth.checkPassword(`${PASSWORD} `)).toBe(false);
    expect(auth.checkPassword(PASSWORD.slice(0, -1))).toBe(false);
    expect(auth.checkPassword(PASSWORD.repeat(100))).toBe(false);
  });

  test("a cookie it issued is good for 12 h, then not", () => {
    let now = 1_700_000_000_000;
    const auth = new Auth(PASSWORD, () => now);
    const { token, session } = auth.issue();
    expect(session.expiresAtMs).toBe(Math.floor(now / 1000) * 1000 + SESSION_LIFETIME_S * 1000);
    expect(auth.verify(token)).toEqual(session);
    now += SESSION_LIFETIME_S * 1000 - 1000;
    expect(auth.verify(token)).toEqual(session);
    now += 1000;
    expect(auth.verify(token)).toBeUndefined();
  });

  test("a changed expiry, id or signature, or another password's cookie, is refused", () => {
    const auth = new Auth(PASSWORD);
    const { token } = auth.issue();
    const [v, expires, id, signature] = token.split(".") as [string, string, string, string];
    expect(auth.verify(`${v}.${Number(expires) + 3600}.${id}.${signature}`)).toBeUndefined();
    expect(auth.verify(`${v}.${expires}.${id}x.${signature}`)).toBeUndefined();
    const flipped = signature[0] === "A" ? `B${signature.slice(1)}` : `A${signature.slice(1)}`;
    expect(auth.verify(`${v}.${expires}.${id}.${flipped}`)).toBeUndefined();
    expect(auth.verify(`v2.${expires}.${id}.${signature}`)).toBeUndefined();
    expect(auth.verify("")).toBeUndefined();
    expect(auth.verify(undefined)).toBeUndefined();
    expect(auth.verify("a.b.c")).toBeUndefined();
    expect(new Auth("another password!").verify(token)).toBeUndefined();
  });

  test("a login survives a restart of the host (same password), but not a logout", () => {
    const first = new Auth(PASSWORD);
    const { token, session } = first.issue();
    const restarted = new Auth(PASSWORD);
    expect(restarted.verify(token)).toEqual(session);
    first.revoke(session);
    expect(first.verify(token)).toBeUndefined();
    expect(first.isValid(session)).toBe(false);
  });

  test("with a revoked file, a logout also outlives the restart", () => {
    const file = join(mkdtempSync(join(tmpdir(), "auth-test-")), "revoked.json");
    const first = new Auth(PASSWORD, Date.now, file);
    const kept = first.issue();
    const out = first.issue();
    first.revoke(out.session);
    const restarted = new Auth(PASSWORD, Date.now, file);
    expect(restarted.verify(out.token)).toBeUndefined();
    expect(restarted.verify(kept.token)).toEqual(kept.session);
    // A damaged file is an empty list, not a crash.
    writeFileSync(file, "{not json");
    expect(new Auth(PASSWORD, Date.now, file).verify(kept.token)).toEqual(kept.session);
  });
});

describe("LoginLimiter: rate limit and lockout with back-off", () => {
  test("one attempt per second per address", () => {
    let now = 0;
    const limiter = new LoginLimiter(() => now);
    expect(limiter.attempt("192.0.2.1")).toEqual({ allowed: true });
    now = 400;
    expect(limiter.attempt("192.0.2.1")).toEqual({ allowed: false, retryAfterS: 1 });
    expect(limiter.attempt("192.0.2.2")).toEqual({ allowed: true });
    now = 1000;
    expect(limiter.attempt("192.0.2.1")).toEqual({ allowed: true });
  });

  test("after 5 failures: 30 s, then doubling per failure up to an hour; success clears it", () => {
    let now = 0;
    const limiter = new LoginLimiter(() => now);
    const address = "198.51.100.7";
    const locks: number[] = [];
    for (let i = 1; i <= 13; i++) {
      const verdict = limiter.attempt(address);
      expect(verdict.allowed).toBe(true);
      const lockS = limiter.fail(address);
      locks.push(lockS);
      // Waiting out the lockout (or the 1 s spacing) makes the next attempt possible, not sooner.
      const waitS = Math.max(lockS, 1);
      now += waitS * 1000 - 1;
      expect(limiter.attempt(address)).toEqual({ allowed: false, retryAfterS: 1 });
      now += 1;
    }
    // Hand calculation: 4 free failures, then 30 * 2^(n - 5) s, capped at 3600 s.
    expect(FREE_FAILURES).toBe(5);
    expect(LOCKOUT_BASE_S).toBe(30);
    expect(LOCKOUT_MAX_S).toBe(3600);
    expect(locks).toEqual([0, 0, 0, 0, 30, 60, 120, 240, 480, 960, 1920, 3600, 3600]);
    expect(limiter.attempt(address).allowed).toBe(true);
    limiter.succeed(address);
    now += 1000;
    for (let i = 1; i <= 4; i++) {
      expect(limiter.attempt(address).allowed).toBe(true);
      expect(limiter.fail(address)).toBe(0);
      now += 1000;
    }
  });

  test("a locked-out address is told how long to wait", () => {
    let now = 0;
    const limiter = new LoginLimiter(() => now);
    for (let i = 0; i < FREE_FAILURES; i++) {
      limiter.attempt("192.0.2.9");
      limiter.fail("192.0.2.9");
      now += 1000;
    }
    // The 5th failure was at 4 s: locked until 34 s.
    expect(limiter.attempt("192.0.2.9")).toEqual({ allowed: false, retryAfterS: 29 });
  });

  test("failures are forgotten after a day without attempts", () => {
    let now = 0;
    const limiter = new LoginLimiter(() => now);
    for (let i = 0; i < FREE_FAILURES - 1; i++) {
      limiter.attempt("192.0.2.3");
      limiter.fail("192.0.2.3");
      now += 1000;
    }
    now += FAILURE_MEMORY_S * 1000 + 1;
    limiter.attempt("192.0.2.3");
    expect(limiter.fail("192.0.2.3")).toBe(0);
  });

  test("IPv6 addresses count per /64, IPv4-mapped ones as IPv4", () => {
    expect(addressKey("::ffff:192.0.2.1")).toBe("192.0.2.1");
    expect(addressKey("192.0.2.1")).toBe("192.0.2.1");
    expect(addressKey("2001:db8:1:2:3:4:5:6")).toBe("2001:db8:1:2::/64");
    expect(addressKey("2001:0db8:0001:0002::9")).toBe("2001:db8:1:2::/64");
    expect(addressKey("2001:db8::1")).toBe("2001:db8:0:0::/64");
    expect(addressKey("::1")).toBe("0:0:0:0::/64");
    let now = 0;
    const limiter = new LoginLimiter(() => now);
    limiter.attempt("2001:db8:1:2::a");
    expect(limiter.attempt("2001:db8:1:2::b").allowed).toBe(false);
    expect(limiter.attempt("2001:db8:1:3::a").allowed).toBe(true);
    now += 1000;
    expect(limiter.size).toBe(2);
  });
});

describe("requests", () => {
  test("the client address comes from the trusted proxy header's last entry, if configured", () => {
    const headers = { "x-forwarded-for": "203.0.113.5, 198.51.100.2", "x-real-ip": "203.0.113.9" };
    expect(clientAddress(headers, "127.0.0.1", undefined)).toBe("127.0.0.1");
    expect(clientAddress(headers, "127.0.0.1", "X-Forwarded-For")).toBe("198.51.100.2");
    expect(clientAddress(headers, "127.0.0.1", "X-Real-IP")).toBe("203.0.113.9");
    expect(clientAddress({}, "127.0.0.1", "X-Forwarded-For")).toBe("127.0.0.1");
    expect(clientAddress({}, undefined, undefined)).toBe("unknown");
  });

  test("cookies are read by name; the session cookie is HttpOnly, Secure, SameSite=Strict", () => {
    expect(readCookie("a=1; drone_sim_session=v1.x.y.z; b=2", "drone_sim_session")).toBe(
      "v1.x.y.z",
    );
    expect(readCookie("a=1", "drone_sim_session")).toBeUndefined();
    expect(readCookie(undefined, "drone_sim_session")).toBeUndefined();
    expect(sessionCookie("tok", "/sim/", 43200)).toBe(
      "drone_sim_session=tok; Path=/sim/; Max-Age=43200; HttpOnly; Secure; SameSite=Strict",
    );
  });

  test("the CSP allows no inline script or style; HSTS only in remote mode", () => {
    expect(CONTENT_SECURITY_POLICY).not.toMatch(/unsafe/);
    expect(CONTENT_SECURITY_POLICY).toMatch(/script-src 'self'/);
    expect(CONTENT_SECURITY_POLICY).toMatch(/frame-ancestors 'none'/);
    expect(securityHeaders(true)["strict-transport-security"]).toBe("max-age=31536000");
    expect(securityHeaders(false)["strict-transport-security"]).toBeUndefined();
    expect(securityHeaders(false)["x-frame-options"]).toBe("DENY");
  });

  test("the login page has no inline script or style and escapes its message", () => {
    const html = loginPage(`<script>alert("x")</script>`);
    expect(html).not.toMatch(/<script/);
    expect(html).not.toMatch(/<style|style=/);
    expect(html).toContain("&lt;script&gt;alert(&quot;x&quot;)&lt;/script&gt;");
    expect(html).toContain('action="login"');
  });
});
