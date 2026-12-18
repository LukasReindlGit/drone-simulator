// Runs a solver program (XFOIL, AVL) in a fresh temporary directory, feeding it a script on stdin.
// The programs come from docker/aero; their paths can be overridden with DRONE_SIM_XFOIL and
// DRONE_SIM_AVL.
import { spawn } from "node:child_process";
import { mkdtemp, readFile, rm, writeFile } from "node:fs/promises";
import { tmpdir } from "node:os";
import { join } from "node:path";

export interface ProgramRun {
  stdout: string;
  /** The files named in `outputs`, read back after the program exited. Missing files are absent. */
  files: Map<string, string>;
}

/**
 * Writes `inputs` into a new temporary directory, runs `program` there with `stdin`, and reads the
 * files named in `outputs`. Rejects if the program cannot start, exits non-zero or runs longer than
 * `timeoutMs`. The directory is removed afterwards.
 */
export async function runProgram(
  program: string,
  stdin: string,
  inputs: Readonly<Record<string, string>>,
  outputs: readonly string[],
  timeoutMs = 120_000,
): Promise<ProgramRun> {
  const dir = await mkdtemp(join(tmpdir(), "drone-sim-aero-"));
  try {
    for (const [name, text] of Object.entries(inputs)) await writeFile(join(dir, name), text);
    const stdout = await new Promise<string>((resolve, reject) => {
      const child = spawn(program, [], { cwd: dir, stdio: ["pipe", "pipe", "pipe"] });
      const chunks: Buffer[] = [];
      child.stdout.on("data", (c: Buffer) => chunks.push(c));
      child.stderr.on("data", (c: Buffer) => chunks.push(c));
      const timer = setTimeout(() => {
        child.kill("SIGKILL");
        reject(new Error(`${program} ran longer than ${timeoutMs} ms`));
      }, timeoutMs);
      child.on("error", (e) => {
        clearTimeout(timer);
        reject(new Error(`${program} could not start: ${e.message}`));
      });
      child.on("close", (code) => {
        clearTimeout(timer);
        const text = Buffer.concat(chunks).toString("utf8");
        if (code === 0) resolve(text);
        else reject(new Error(`${program} exited with ${code}:\n${text.slice(-2000)}`));
      });
      child.stdin.on("error", () => {
        // The program may exit before reading all of stdin; its exit code decides.
      });
      child.stdin.end(stdin);
    });
    const files = new Map<string, string>();
    for (const name of outputs) {
      try {
        files.set(name, await readFile(join(dir, name), "utf8"));
      } catch (e) {
        if ((e as NodeJS.ErrnoException).code !== "ENOENT") throw e;
      }
    }
    return { stdout, files };
  } finally {
    await rm(dir, { recursive: true, force: true });
  }
}
