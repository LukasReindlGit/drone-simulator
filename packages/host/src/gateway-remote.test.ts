// Remote mode of the gateway (#28), over real HTTP and WebSocket connections on 127.0.0.1:
// unauthenticated requests and upgrades are refused, wrong passwords are rate limited, a login
// gets a session cookie that opens the WebSocket, one browser flies at a time, logout ends it, the
// security headers are on every response, and the path prefix holds.
import { mkdirSync, mkdtempSync, writeFileSync } from "node:fs";
import { request } from "node:http";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { afterEach, beforeEach, describe, expect, test } from "vitest";
import WebSocket from "ws";
import { Auth, CONTENT_SECURITY_POLICY, LOCKOUT_BASE_S } from "./auth.js";
import {
  CLOSE_LOGGED_OUT,
  CLOSE_REPLACED,
  Gateway,
  type GatewayOptions,
  REPLACED_REASON,
} from "./gateway.js";

const PASSWORD = "correct horse battery";
const ORIGIN = "https://example.com";

let dir: string;
let gateway: Gateway | undefined;
let port = 0;
/** The Auth's clock, ms; tests move it. */
let now = 1_700_000_000_000;
const sockets: WebSocket[] = [];
const events: string[] = [];

beforeEach(() => {
  dir = mkdtempSync(join(tmpdir(), "gateway-remote-test-"));
  writeFileSync(join(dir, "index.html"), "<h1>hello</h1>");
  mkdirSync(join(dir, "assets"));
  writeFileSync(join(dir, "assets", "app.js"), "export {};");
  now = 1_700_000_000_000;
  events.length = 0;
});

afterEach(async () => {
  for (const s of sockets.splice(0)) s.terminate();
  await gateway?.close();
  gateway = undefined;
});

async function start(options: Partial<GatewayOptions> = {}) {
  gateway = new Gateway({
    staticDir: dir,
    basePath: "/sim/",
    remote: {
      auth: new Auth(PASSWORD, () => now),
      origin: ORIGIN,
      trustedProxyHeader: "X-Forwarded-For",
    },
    onSecurityEvent: (line) => events.push(line),
    ...options,
  });
  ({ port } = await gateway.start());
  return gateway;
}

interface Reply {
  status: number;
  headers: Record<string, string | string[] | undefined>;
  body: string;
}

/** One raw HTTP request (fetch would follow redirects and hide Set-Cookie details). */
function http(
  method: string,
  path: string,
  headers: Record<string, string> = {},
  body?: string,
): Promise<Reply> {
  return new Promise((resolve, reject) => {
    const req = request({ host: "127.0.0.1", port, method, path, headers }, (res) => {
      const chunks: Buffer[] = [];
      res.on("data", (c: Buffer) => chunks.push(c));
      res.on("end", () =>
        resolve({
          status: res.statusCode ?? 0,
          headers: res.headers,
          body: Buffer.concat(chunks).toString("utf8"),
        }),
      );
    });
    req.on("error", reject);
    req.end(body);
  });
}

const FORM = { "content-type": "application/x-www-form-urlencoded", origin: ORIGIN };

function login(password: string, address = "203.0.113.10"): Promise<Reply> {
  return http(
    "POST",
    "/sim/login",
    { ...FORM, "x-forwarded-for": address },
    new URLSearchParams({ password }).toString(),
  );
}

/** Logs in and returns the `Cookie` header value. */
async function cookieFor(address = "203.0.113.10"): Promise<string> {
  const r = await login(PASSWORD, address);
  expect(r.status).toBe(303);
  const setCookie = (r.headers["set-cookie"] as string[])[0] as string;
  return setCookie.split(";")[0] as string;
}

/** Opens the WebSocket; resolves with the socket once open, or with the refusal's HTTP status. */
function openSocket(
  headers: Record<string, string>,
  path = "/sim/ws",
): Promise<{ ws: WebSocket; status?: never } | { status: number; ws?: never }> {
  return new Promise((resolve, reject) => {
    const ws = new WebSocket(`ws://127.0.0.1:${port}${path}`, { headers });
    sockets.push(ws);
    ws.once("open", () => resolve({ ws }));
    ws.once("unexpected-response", (_req, res) => resolve({ status: res.statusCode ?? 0 }));
    ws.once("error", reject);
  });
}

function closed(ws: WebSocket): Promise<{ code: number; reason: string }> {
  return new Promise((resolve) =>
    ws.once("close", (code, reason) => resolve({ code, reason: reason.toString("utf8") })),
  );
}

describe("remote mode: nothing without a login", () => {
  test("every route but the login answers 401 or sends the browser to the login", async () => {
    await start();
    const page = await http("GET", "/sim/");
    expect(page.status).toBe(303);
    expect(page.headers.location).toBe("/sim/login");
    expect((await http("GET", "/sim/index.html")).status).toBe(303);
    expect((await http("GET", "/sim/assets/app.js")).status).toBe(401);
    expect((await http("GET", "/sim/auth")).status).toBe(401);
    expect((await http("GET", "/sim/missing")).status).toBe(401);
    expect((await http("POST", "/sim/")).status).toBe(401);
    // A path that climbs out of the prefix and back in is still behind the login.
    expect((await http("GET", "/sim/../sim/assets/app.js")).status).toBe(401);
    expect((await http("GET", "/sim/%2e%2e/sim/assets/app.js")).status).toBe(401);
    expect(page.body).not.toContain("hello");
    // A forged or expired-looking cookie changes nothing.
    const forged = await http("GET", "/sim/assets/app.js", {
      cookie: "drone_sim_session=v1.9999999999.abc.def",
    });
    expect(forged.status).toBe(401);
  });

  test("the login page and its style need no login", async () => {
    await start();
    const page = await http("GET", "/sim/login");
    expect(page.status).toBe(200);
    expect(page.headers["content-type"]).toContain("text/html");
    expect(page.headers["cache-control"]).toBe("no-store");
    expect(page.body).toContain('<form method="post" action="login">');
    expect(page.body).toContain('type="password"');
    const css = await http("GET", "/sim/login.css");
    expect(css.status).toBe(200);
    expect(css.headers["content-type"]).toContain("text/css");
  });

  test("the WebSocket upgrade needs a session cookie and the configured origin", async () => {
    await start();
    expect((await openSocket({ origin: ORIGIN })).status).toBe(401);
    expect(
      (await openSocket({ origin: ORIGIN, cookie: "drone_sim_session=v1.1.a.b" })).status,
    ).toBe(401);
    const cookie = await cookieFor();
    expect((await openSocket({ cookie })).status).toBe(403);
    expect((await openSocket({ cookie, origin: "https://evil.example.com" })).status).toBe(403);
    expect((await openSocket({ cookie, origin: "http://example.com" })).status).toBe(403);
    expect((await openSocket({ cookie, origin: ORIGIN }, "/ws")).status).toBe(404);
    const { ws } = await openSocket({ cookie, origin: ORIGIN });
    expect(ws?.readyState).toBe(WebSocket.OPEN);
    expect(events.some((e) => e.includes("evil.example.com"))).toBe(true);
  });
});

describe("remote mode: login", () => {
  test("the right password sets a strict session cookie and opens the app", async () => {
    await start();
    const r = await login(PASSWORD);
    expect(r.status).toBe(303);
    expect(r.headers.location).toBe("/sim/");
    const setCookie = (r.headers["set-cookie"] as string[])[0] as string;
    expect(setCookie).toMatch(/^drone_sim_session=v1\.\d+\.[\w-]+\.[\w-]+; /);
    expect(setCookie).toContain("; Path=/sim/");
    expect(setCookie).toContain("; Max-Age=43200");
    expect(setCookie).toContain("; HttpOnly");
    expect(setCookie).toContain("; Secure");
    expect(setCookie).toContain("; SameSite=Strict");
    const cookie = setCookie.split(";")[0] as string;
    const page = await http("GET", "/sim/", { cookie });
    expect(page.status).toBe(200);
    expect(page.body).toBe("<h1>hello</h1>");
    expect((await http("GET", "/sim/assets/app.js", { cookie })).status).toBe(200);
    const auth = await http("GET", "/sim/auth", { cookie });
    expect(JSON.parse(auth.body)).toEqual({ remote: true });
    // Logged in, the login page sends the browser on to the app.
    expect((await http("GET", "/sim/login", { cookie })).headers.location).toBe("/sim/");
  });

  test("a wrong password, another origin or a non-form body gets no cookie", async () => {
    await start();
    const wrong = await login("wrong password!!");
    expect(wrong.status).toBe(401);
    expect(wrong.headers["set-cookie"]).toBeUndefined();
    expect(wrong.body).toContain("Wrong password.");
    now += 1000;
    const body = new URLSearchParams({ password: PASSWORD }).toString();
    const foreign = await http(
      "POST",
      "/sim/login",
      { ...FORM, origin: "https://evil.example.com" },
      body,
    );
    expect(foreign.status).toBe(403);
    const noOrigin = await http(
      "POST",
      "/sim/login",
      { "content-type": "application/x-www-form-urlencoded" },
      body,
    );
    expect(noOrigin.status).toBe(403);
    const json = await http(
      "POST",
      "/sim/login",
      { origin: ORIGIN, "content-type": "application/json" },
      JSON.stringify({ password: PASSWORD }),
    );
    expect(json.status).toBe(415);
    now += 1000;
    const huge = await http("POST", "/sim/login", FORM, `password=${"x".repeat(10_000)}`);
    expect(huge.status).toBe(413);
    for (const r of [foreign, noOrigin, json, huge]) {
      expect(r.headers["set-cookie"]).toBeUndefined();
    }
  });

  test("wrong passwords are rate limited and locked out per client address, with back-off", async () => {
    await start();
    // Two attempts within a second: the second is refused before the password is looked at.
    expect((await login("wrong password!!")).status).toBe(401);
    const tooFast = await login(PASSWORD);
    expect(tooFast.status).toBe(429);
    expect(tooFast.headers["retry-after"]).toBe("1");
    expect(tooFast.headers["set-cookie"]).toBeUndefined();
    // Failures 2 to 5, a second apart: the 5th starts a 30 s lockout.
    for (let i = 2; i <= 5; i++) {
      now += 1000;
      const r = await login("wrong password!!");
      expect(r.status).toBe(401);
      if (i === 5) expect(r.body).toContain(`Try again in ${LOCKOUT_BASE_S} s.`);
    }
    now += 10_000;
    const locked = await login(PASSWORD);
    expect(locked.status).toBe(429);
    expect(locked.headers["retry-after"]).toBe("20");
    expect(locked.headers["set-cookie"]).toBeUndefined();
    // Another client address (from the trusted proxy header) is not affected.
    expect((await login(PASSWORD, "198.51.100.20")).status).toBe(303);
    // The 6th failure doubles the lockout.
    now += 20_000;
    expect((await login("wrong password!!")).body).toContain("Try again in 60 s.");
    now += 60_000;
    expect((await login(PASSWORD)).status).toBe(303);
    expect(events.filter((e) => e.startsWith("failed login from 203.0.113.10")).length).toBe(6);
    expect(events).toContain("failed login from 203.0.113.10: locked out for 30 s");
  });
});

describe("remote mode: slow logins", () => {
  test("logins whose bodies are held back still count towards the lockout", async () => {
    await start();
    // Seven attempts a second apart, none of them sending its password yet.
    const pending: { finish: () => void; reply: Promise<Reply> }[] = [];
    for (let i = 0; i < 7; i++) {
      const body = "password=wrong+password+!!";
      const req = request({
        host: "127.0.0.1",
        port,
        method: "POST",
        path: "/sim/login",
        headers: { ...FORM, "content-length": String(body.length) },
      });
      const reply = new Promise<Reply>((resolve, reject) => {
        req.on("response", (res) => {
          res.resume();
          res.on("end", () =>
            resolve({ status: res.statusCode ?? 0, headers: res.headers, body: "" }),
          );
        });
        req.on("error", reject);
      });
      req.flushHeaders();
      pending.push({ finish: () => req.end(body), reply });
      // Let the host see the request before the clock moves on.
      await new Promise((r) => setTimeout(r, 30));
      now += 1000;
    }
    for (const p of pending) p.finish();
    const statuses = await Promise.all(pending.map((p) => p.reply.then((r) => r.status)));
    // Five passwords are checked; from then on the address is locked out.
    expect(statuses).toEqual([401, 401, 401, 401, 401, 429, 429]);
  });
});

describe("remote mode: one pilot, logout, expiry", () => {
  test("a new login takes over from an older one and the old page is told (#32)", async () => {
    await start();
    const alice = await cookieFor("203.0.113.10");
    const bob = await cookieFor("203.0.113.11");
    const first = (await openSocket({ cookie: alice, origin: ORIGIN })).ws as WebSocket;
    const firstClosed = closed(first);
    // Bob logged in with the same password later: he flies, the first page is told it was replaced.
    const second = (await openSocket({ cookie: bob, origin: ORIGIN })).ws as WebSocket;
    expect(await firstClosed).toEqual({ code: CLOSE_REPLACED, reason: REPLACED_REASON });
    expect(second.readyState).toBe(WebSocket.OPEN);
    // The same login connecting again (a reload) takes over from its own older connection.
    const secondClosed = closed(second);
    const again = (await openSocket({ cookie: bob, origin: ORIGIN })).ws as WebSocket;
    expect((await secondClosed).code).toBe(CLOSE_REPLACED);
    expect(again.readyState).toBe(WebSocket.OPEN);
  });

  test("a stranger without the password cannot take over", async () => {
    await start();
    const alice = await cookieFor("203.0.113.10");
    const first = (await openSocket({ cookie: alice, origin: ORIGIN })).ws as WebSocket;
    const stranger = await openSocket({ origin: ORIGIN });
    expect(stranger.status).toBe(401);
    expect(first.readyState).toBe(WebSocket.OPEN);
  });

  test("logout ends the cookie and the open connection", async () => {
    await start();
    const cookie = await cookieFor();
    const { ws } = await openSocket({ cookie, origin: ORIGIN });
    const end = closed(ws as WebSocket);
    // Logout is a POST from the app's origin.
    expect((await http("GET", "/sim/logout", { cookie })).status).toBe(405);
    expect((await http("POST", "/sim/logout", { cookie })).status).toBe(403);
    const out = await http("POST", "/sim/logout", { cookie, origin: ORIGIN });
    expect(out.status).toBe(303);
    expect(out.headers.location).toBe("/sim/login");
    expect((out.headers["set-cookie"] as string[])[0]).toContain("Max-Age=0");
    expect((await end).code).toBe(CLOSE_LOGGED_OUT);
    expect((await http("GET", "/sim/", { cookie })).status).toBe(303);
    expect((await openSocket({ cookie, origin: ORIGIN })).status).toBe(401);
  });

  test("after 12 h the login has expired: the connection is closed and the cookie refused", async () => {
    await start({ heartbeatMs: 30 });
    const cookie = await cookieFor();
    const { ws } = await openSocket({ cookie, origin: ORIGIN });
    const end = closed(ws as WebSocket);
    now += 12 * 3600 * 1000;
    expect((await end).code).toBe(CLOSE_LOGGED_OUT);
    expect((await http("GET", "/sim/assets/app.js", { cookie })).status).toBe(401);
  });

  test("a browser that stops answering pings is dropped", async () => {
    await start({ heartbeatMs: 30 });
    const cookie = await cookieFor();
    const ws = new WebSocket(`ws://127.0.0.1:${port}/sim/ws`, {
      headers: { cookie, origin: ORIGIN },
      autoPong: false,
    });
    sockets.push(ws);
    const end = closed(ws);
    await new Promise((r) => ws.once("open", r));
    const { code } = await end;
    // Terminated by the host without a close frame.
    expect(code).toBe(1006);
  });
});

describe("headers and path prefix", () => {
  test("every response carries the security headers, HSTS included in remote mode", async () => {
    await start();
    const cookie = await cookieFor();
    const replies = [
      await http("GET", "/sim/login"),
      await http("GET", "/sim/", { cookie }),
      await http("GET", "/sim/assets/app.js", { cookie }),
      await http("GET", "/sim/assets/app.js"),
      await http("GET", "/elsewhere"),
    ];
    const observed: string[] = [];
    for (const r of replies) {
      expect(r.headers["content-security-policy"]).toBe(CONTENT_SECURITY_POLICY);
      expect(r.headers["x-content-type-options"]).toBe("nosniff");
      expect(r.headers["x-frame-options"]).toBe("DENY");
      expect(r.headers["referrer-policy"]).toBe("same-origin");
      expect(r.headers["cross-origin-opener-policy"]).toBe("same-origin");
      expect(r.headers["cross-origin-resource-policy"]).toBe("same-origin");
      expect(r.headers["permissions-policy"]).toContain("camera=()");
      expect(r.headers["strict-transport-security"]).toBe("max-age=31536000");
    }
    for (const name of Object.keys(replies[1]?.headers ?? {}).sort()) {
      observed.push(`${name}: ${replies[1]?.headers[name]}`);
    }
    console.info(`headers of the app page in remote mode:\n  ${observed.join("\n  ")}`);
  });

  test("the app lives under the prefix only; the bare prefix is redirected", async () => {
    await start();
    expect((await http("GET", "/")).status).toBe(404);
    expect((await http("GET", "/login")).status).toBe(404);
    const bare = await http("GET", "/sim");
    expect(bare.status).toBe(308);
    expect(bare.headers.location).toBe("/sim/");
  });

  test("local mode: no login, the same headers but no HSTS, and the prefix works too", async () => {
    gateway = new Gateway({ staticDir: dir, basePath: "/sim/" });
    const started = await gateway.start();
    port = started.port;
    expect(started.url).toBe(`http://127.0.0.1:${port}/sim/`);
    const page = await http("GET", "/sim/");
    expect(page.status).toBe(200);
    expect(page.headers["content-security-policy"]).toBe(CONTENT_SECURITY_POLICY);
    expect(page.headers["strict-transport-security"]).toBeUndefined();
    expect(JSON.parse((await http("GET", "/sim/auth")).body)).toEqual({ remote: false });
    expect((await http("GET", "/sim/login")).status).toBe(404);
    expect((await http("GET", "/index.html")).status).toBe(404);
    expect((await openSocket({}, "/ws")).status).toBe(404);
    const a = await openSocket({});
    const b = await openSocket({});
    // Locally several browsers may watch.
    expect(a.ws?.readyState).toBe(WebSocket.OPEN);
    expect(b.ws?.readyState).toBe(WebSocket.OPEN);
  });
});
