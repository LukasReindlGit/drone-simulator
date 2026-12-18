// `node packages/host/dist/fly-main.js`: what scripts/fly.sh runs, inside SITL's network namespace
// (#22). Flies the example tailsitter until the browser asks for a reset (exit code
// RESET_EXIT_CODE: the script restarts SITL and this host) or the process gets SIGINT or SIGTERM
// (exit code 0). Environment:
//   DRONE_SIM_PARAMS   the parameter file SITL was started with (checked against the profile's)
//   DRONE_SIM_HOST     address the gateway listens on, default 127.0.0.1
//   DRONE_SIM_PORT     its port, default 8080
//   DRONE_SIM_LOG_DIR  keep a flight log per flight there (about 12 MB per minute); default none
//   DRONE_SIM_BASE_PATH  URL path prefix, e.g. /sim/ behind a reverse proxy; default /
//   DRONE_SIM_REMOTE   1: remote mode (#28), login required; then also, from auth.ts:
//     DRONE_SIM_PASSWORD_FILE or DRONE_SIM_PASSWORD, DRONE_SIM_ORIGIN, DRONE_SIM_TRUSTED_PROXY_HEADER.
//     Without a password the host refuses to start.
//   DRONE_SIM_REVOKED_FILE  remote mode: where logouts are kept across restarts (scripts/fly.sh:
//     .cache/remote-revoked.json); default: in memory only
import { join } from "node:path";
import { fileURLToPath } from "node:url";
import { compileAircraft } from "@drone-sim/design";
import { aeroInfo } from "./aero-bake.js";
import { Auth, remoteConfigFromEnv } from "./auth.js";
import { findExampleAeroBake, loadExampleAircraft } from "./example-aircraft.js";
import { ExternalSitlLauncher } from "./external-sitl.js";
import { FlyHost, RESET_EXIT_CODE } from "./fly.js";
import { fileLogSink, type LogSink } from "./recorder.js";

const SITE = fileURLToPath(new URL("../../web/site", import.meta.url));

/** Drops every line: flying for fun keeps no log unless asked to. */
const discard: LogSink = { write() {}, close: async () => {} };

async function main(): Promise<number> {
  const env = process.env;
  // Remote mode is checked first: without a password nothing starts. Anything but 1, 0 or unset is
  // refused, so a misspelt switch cannot start an open host.
  const remoteSwitch = env.DRONE_SIM_REMOTE ?? "";
  if (!["", "0", "1"].includes(remoteSwitch)) {
    throw new Error(`DRONE_SIM_REMOTE must be 1 or 0, not ${JSON.stringify(remoteSwitch)}`);
  }
  const remote = remoteSwitch === "1" ? remoteConfigFromEnv(env) : undefined;
  const loaded = loadExampleAircraft();
  // The aero bake in examples/<name>/baked (scripts/fly.sh bakes it first): current, stale (flown
  // anyway, and the page says so) or none (no aerodynamics).
  const bake = findExampleAeroBake();
  const { model } = compileAircraft(loaded, bake.status === "none" ? {} : { aero: bake.tables });
  console.log(
    bake.status === "none"
      ? "fly: no aero bake: flying without aerodynamics"
      : `fly: aero: ${bake.tables.level} bake${bake.status === "stale" ? " (stale)" : ""}, ${bake.path}`,
  );
  const launcher = new ExternalSitlLauncher({
    address: "127.0.0.1",
    ...(env.DRONE_SIM_PARAMS === undefined ? {} : { paramFile: env.DRONE_SIM_PARAMS }),
  });
  const logDir = env.DRONE_SIM_LOG_DIR;
  const host = new FlyHost({
    staticDir: SITE,
    host: env.DRONE_SIM_HOST ?? "127.0.0.1",
    port: Number(env.DRONE_SIM_PORT ?? 8080),
    name: loaded.aircraft.name,
    skeleton: loaded.skeleton,
    model,
    aero: aeroInfo(bake),
    launcher,
    firmwareStatus: () => launcher.mav?.status,
    openLog: () =>
      logDir === undefined
        ? discard
        : fileLogSink(
            join(logDir, `flight-${new Date().toISOString().replace(/[:.]/g, "-")}.jsonl`),
          ),
    log: (line) => console.log(line),
    ...(env.DRONE_SIM_BASE_PATH === undefined ? {} : { basePath: env.DRONE_SIM_BASE_PATH }),
    ...(remote === undefined
      ? {}
      : {
          remote: {
            auth: new Auth(remote.password, Date.now, env.DRONE_SIM_REVOKED_FILE || undefined),
            origin: remote.origin,
            ...(remote.trustedProxyHeader === undefined
              ? {}
              : { trustedProxyHeader: remote.trustedProxyHeader }),
          },
        }),
  });
  if (remote !== undefined) {
    console.log(
      `fly: remote mode: login required, origin ${remote.origin}, client address from ${remote.trustedProxyHeader ?? "the connection"}`,
    );
    if (remote.trustedProxyHeader === undefined) {
      console.log(
        "fly: warning: no trusted proxy header: behind a reverse proxy every client has the proxy's address, so one client's wrong passwords lock out everyone",
      );
    }
  }
  for (const signal of ["SIGINT", "SIGTERM"] as const) {
    process.on(signal, () => host.end("stop"));
  }
  const { port } = await host.start();
  console.log(`fly: gateway listening on port ${port}`);
  const how = await host.done();
  console.log(how === "reset" ? "fly: reset requested" : "fly: stopped");
  return how === "reset" ? RESET_EXIT_CODE : 0;
}

main().then(
  (code) => process.exit(code),
  (e: unknown) => {
    console.error("fly: the host failed:", e);
    process.exit(1);
  },
);
