// Starting the firmware for a session (docs/07-architecture.md section 8, "starting"): write the
// parameter file, open the link, run SITL. The firmware specifics (file format, Docker flags, the
// JSON link) come from the firmware package; this file only supervises the process.
import { type ChildProcess, spawn } from "node:child_process";
import { mkdirSync, writeFileSync } from "node:fs";
import { join, resolve } from "node:path";
import {
  ArduPilotJsonLink,
  type FirmwareExit,
  type FirmwareInstance,
  formatParamFile,
  type OutputMap,
  type ParamSet,
  sitlDockerArgs,
} from "@drone-sim/firmware-ardupilot";
import type { FirmwareLauncher } from "./session.js";

/** A child process whose end is observed: the session's "SITL exited". */
export interface SupervisedProcess {
  /** Resolves once the process runs; rejects if it could not be started (e.g. no such command). */
  started: Promise<void>;
  /** Resolves when the process has ended, or could not be started. Never rejects. */
  exited: Promise<FirmwareExit>;
  /**
   * SIGTERM, then after `stopTimeoutMs` the `forceStop` hook (if given) and SIGKILL; resolves once
   * the process has ended.
   */
  stop(): Promise<void>;
}

/** Lines of output kept to explain an exit. */
const OUTPUT_TAIL_LINES = 5;

/**
 * Runs `command` and watches it. Its output is read (and the last lines kept for the exit
 * detail), so a chatty process never blocks on a full pipe.
 */
export function superviseProcess(
  command: string,
  args: readonly string[],
  stopTimeoutMs = 15_000,
  /**
   * Runs before the SIGKILL when SIGTERM was not enough. For `docker run`, SIGKILL ends only the
   * CLI and leaves the container running, so this kills the container itself.
   */
  forceStop?: () => Promise<void>,
): SupervisedProcess {
  const child: ChildProcess = spawn(command, args, { stdio: ["ignore", "pipe", "pipe"] });
  const started = new Promise<void>((resolveStart, rejectStart) => {
    child.once("spawn", () => resolveStart());
    child.once("error", (e) => rejectStart(new Error(`could not run ${command}: ${e.message}`)));
  });
  started.catch(() => {});
  const tail: string[] = [];
  const keep = (chunk: Buffer) => {
    for (const line of chunk.toString("utf8").split("\n")) {
      if (line.trim() === "") continue;
      tail.push(line.trim());
      if (tail.length > OUTPUT_TAIL_LINES) tail.shift();
    }
  };
  child.stdout?.on("data", keep);
  child.stderr?.on("data", keep);
  let ended = false;
  const exited = new Promise<FirmwareExit>((resolveExit) => {
    child.once("error", (e) => {
      ended = true;
      resolveExit({ code: null, signal: null, detail: `could not run ${command}: ${e.message}` });
    });
    child.once("close", (code, signal) => {
      ended = true;
      const how = signal === null ? `exit code ${code}` : `signal ${signal}`;
      const output = tail.length === 0 ? "" : `; last output: ${tail.join(" | ")}`;
      resolveExit({ code, signal, detail: `${command} ended with ${how}${output}` });
    });
  });
  return {
    started,
    exited,
    async stop() {
      if (ended) return;
      child.kill("SIGTERM");
      let timer: NodeJS.Timeout | undefined;
      const late = new Promise<"late">((r) => {
        timer = setTimeout(() => r("late"), stopTimeoutMs);
      });
      const first = await Promise.race([exited, late]);
      clearTimeout(timer);
      if (first === "late") {
        try {
          await forceStop?.();
        } finally {
          child.kill("SIGKILL");
          await exited;
        }
      }
    },
  };
}

export interface DockerSitlLauncherOptions {
  /** SITL image tag, as `scripts/sitl.sh image` prints it. */
  image: string;
  /**
   * Where parameter files are written. Docker mounts the file from here, so the path must be the
   * same for this process and the Docker daemon (true when the host runs on the Docker host).
   */
  workDir: string;
  /** IPv4 address SITL sends its servo packets to: this host as seen from the container. */
  fdmAddress: string;
  /** Address the link's UDP socket binds to. */
  linkAddress: string;
  /** UDP port of the link. Default 9002, the port SITL sends to. */
  linkPort?: number;
  /** The link's timeout, ms (default 2000: section 4). */
  linkTimeoutMs?: number;
  /** SITL `--speedup`: 1 for real-time sessions, more for free-run. */
  speedup?: number;
  network?: string;
  mavlinkPort?: number;
  /** The Docker CLI. Default `docker`. */
  docker?: string;
  /** How long a stop waits for the container to end before killing the CLI, ms. */
  stopTimeoutMs?: number;
}

let launches = 0;

/** Runs a short command to its end; resolves whatever its exit code (a best effort). */
async function runToEnd(command: string, args: readonly string[]): Promise<void> {
  await superviseProcess(command, args).exited;
}

/**
 * Runs ArduPlane SITL in its Docker image for each session: one container per session, in the
 * foreground (`docker run` without `--detach`), so the CLI process ends exactly when SITL does.
 * `docker run` forwards SIGTERM to the container (`--sig-proxy`, on by default), and `--rm`
 * removes it once it has stopped.
 */
export class DockerSitlLauncher implements FirmwareLauncher {
  constructor(private readonly o: DockerSitlLauncherOptions) {}

  async launch(params: ParamSet, outputs: OutputMap): Promise<FirmwareInstance> {
    const name = `drone-sim-sitl-session-${process.pid}-${++launches}`;
    const dir = resolve(this.o.workDir);
    mkdirSync(dir, { recursive: true });
    const paramFile = join(dir, `${name}.parm`);
    writeFileSync(
      paramFile,
      formatParamFile(params, [`Written by the session host for container ${name}.`]),
    );
    const link = await ArduPilotJsonLink.open({
      address: this.o.linkAddress,
      ...(this.o.linkPort === undefined ? {} : { port: this.o.linkPort }),
      outputMap: outputs,
      ...(this.o.linkTimeoutMs === undefined ? {} : { timeoutMs: this.o.linkTimeoutMs }),
    });
    let proc: SupervisedProcess;
    try {
      const args = sitlDockerArgs({
        image: this.o.image,
        name,
        paramFile,
        fdmAddress: this.o.fdmAddress,
        ...(this.o.speedup === undefined ? {} : { speedup: this.o.speedup }),
        ...(this.o.network === undefined ? {} : { network: this.o.network }),
        ...(this.o.mavlinkPort === undefined ? {} : { mavlinkPort: this.o.mavlinkPort }),
      });
      const docker = this.o.docker ?? "docker";
      proc = superviseProcess(docker, args, this.o.stopTimeoutMs, () =>
        runToEnd(docker, ["kill", name]),
      );
      await proc.started;
    } catch (e) {
      await link.close();
      throw e;
    }
    return {
      link,
      exited: proc.exited,
      async stop() {
        try {
          await proc.stop();
        } finally {
          await link.close();
        }
      },
    };
  }
}
