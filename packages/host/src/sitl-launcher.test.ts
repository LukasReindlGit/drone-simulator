// Process supervision with real child processes (Node itself and a shell script standing in for
// the Docker CLI). Docker and SITL themselves are not run here: scripts/sitl-session.sh does that.
import { mkdtempSync, readFileSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { COPTER_TAILSITTER, formatParamFile } from "@drone-sim/firmware-ardupilot";
import { describe, expect, test } from "vitest";
import { MemoryLogSink } from "./recorder.js";
import { Session } from "./session.js";
import { DockerSitlLauncher, superviseProcess } from "./sitl-launcher.js";
import { ConstantPilot } from "./test-helpers.js";
import { XWING_SPAWN, XWING_TAILSITTER } from "./xwing-tailsitter.js";

const node = process.execPath;

describe("superviseProcess", () => {
  test("an exit on its own resolves `exited` with the code and the last output", async () => {
    const p = superviseProcess(node, ["-e", "console.error('SITL: panic'); process.exit(3)"]);
    expect(await p.exited).toEqual({
      code: 3,
      signal: null,
      detail: `${node} ended with exit code 3; last output: SITL: panic`,
    });
    await p.stop(); // already ended: nothing to do
  });

  test("stop() sends SIGTERM and waits for the end", async () => {
    const p = superviseProcess(node, ["-e", "setInterval(() => {}, 1000)"]);
    await p.stop();
    expect(await p.exited).toMatchObject({ code: null, signal: "SIGTERM" });
  });

  test("stop() kills a process that ignores SIGTERM", async () => {
    const p = superviseProcess(
      node,
      ["-e", "process.on('SIGTERM', () => {}); console.log('ready'); setInterval(() => {}, 1000)"],
      200,
    );
    // Wait until the handler is installed, or SIGTERM would end it at once.
    await new Promise((r) => setTimeout(r, 300));
    await p.stop();
    expect(await p.exited).toMatchObject({ signal: "SIGKILL" });
  });

  test("a command that cannot be run ends at once with a reason", async () => {
    const p = superviseProcess("/nonexistent/docker", ["run"]);
    expect((await p.exited).detail).toMatch(/^could not run \/nonexistent\/docker: .*ENOENT/);
  });
});

/** A stand-in for the Docker CLI: records its arguments next to itself, then runs `body`. */
function fakeDocker(body: string): { docker: string; dir: string } {
  const dir = mkdtempSync(join(tmpdir(), "drone-sim-launcher-"));
  const docker = join(dir, "docker");
  writeFileSync(docker, `#!/bin/sh\necho "$@" > "${dir}/args"\n${body}\n`, { mode: 0o755 });
  return { docker, dir };
}

describe("DockerSitlLauncher", () => {
  test("writes the parameter file, opens the link and runs SITL with it; stop() ends both", async () => {
    const { docker, dir } = fakeDocker("exec sleep 60");
    const launcher = new DockerSitlLauncher({
      image: "drone-sim-sitl:test",
      workDir: join(dir, "work"),
      fdmAddress: "127.0.0.1",
      linkAddress: "127.0.0.1",
      linkPort: 0,
      docker,
    });
    const params = COPTER_TAILSITTER.params(XWING_TAILSITTER);
    const sitl = await launcher.launch(params, COPTER_TAILSITTER.outputs(XWING_TAILSITTER));
    await new Promise((r) => setTimeout(r, 200));
    const args = readFileSync(join(dir, "args"), "utf8").trim().split(" ");
    expect(args.slice(0, 3)).toEqual(["run", "--rm", "--init"]);
    const name = args[args.indexOf("--name") + 1] ?? "";
    expect(name).toMatch(/^drone-sim-sitl-session-\d+-\d+$/);
    const mount = args[args.indexOf("--volume") + 1] ?? "";
    const paramFile = mount.replace(/:\/params\/defaults\.parm:ro$/, "");
    expect(paramFile).toBe(join(dir, "work", `${name}.parm`));
    expect(readFileSync(paramFile, "utf8")).toBe(
      formatParamFile(params, [`Written by the session host for container ${name}.`]),
    );
    expect(args).toContain("JSON:127.0.0.1");
    await sitl.stop();
    expect(await sitl.exited).toMatchObject({ signal: "SIGTERM" });
    await expect(sitl.link.nextFrame()).rejects.toThrow(/closed/);
  });

  test("a session whose SITL process dies ends in sitl_exited", async () => {
    const { docker, dir } = fakeDocker("sleep 0.3; echo 'killed' >&2; exit 137");
    const log = new MemoryLogSink();
    const session = new Session({
      profile: COPTER_TAILSITTER,
      launcher: new DockerSitlLauncher({
        image: "drone-sim-sitl:test",
        workDir: dir,
        fdmAddress: "127.0.0.1",
        linkAddress: "127.0.0.1",
        linkPort: 0,
        docker,
      }),
      pacing: "free-run",
      openLog: () => log,
    });
    const end = await session.fly({
      model: XWING_TAILSITTER,
      spawn: XWING_SPAWN,
      pilot: new ConstantPilot(),
    });
    expect(end).toMatchObject({
      kind: "failed",
      failure: {
        kind: "sitl_exited",
        exit: {
          code: 137,
          signal: null,
          detail: `${docker} ended with exit code 137; last output: killed`,
        },
      },
    });
  });
});
