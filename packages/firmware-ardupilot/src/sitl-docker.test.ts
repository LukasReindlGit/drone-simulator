import { readFileSync } from "node:fs";
import { describe, expect, test } from "vitest";
import { sitlDockerArgs } from "./sitl-docker.js";

const BASE = {
  image: "drone-sim-sitl:plane-4.7.3",
  name: "drone-sim-sitl-session-1",
  paramFile: "/tmp/session/params.parm",
  fdmAddress: "172.17.0.1",
};

describe("sitlDockerArgs", () => {
  test("runs the pinned image in the foreground with the parameter file and a wiped EEPROM", () => {
    expect(sitlDockerArgs({ ...BASE, speedup: 100, mavlinkPort: 15760 })).toEqual([
      "run",
      "--rm",
      "--init",
      "--name",
      "drone-sim-sitl-session-1",
      "--cpus",
      "1",
      "--memory",
      "512m",
      "--read-only",
      "--tmpfs",
      "/sitl:rw,mode=1777,size=64m",
      "--volume",
      "/tmp/session/params.parm:/params/defaults.parm:ro",
      "--publish",
      "127.0.0.1:15760:5760/tcp",
      "drone-sim-sitl:plane-4.7.3",
      "--model",
      "JSON:172.17.0.1",
      "--defaults",
      "/params/defaults.parm",
      "--wipe",
      "--serial0",
      "tcp:0",
      "--speedup",
      "100",
      "-I0",
    ]);
  });

  test("the SITL flags are the ones scripts/sitl.sh uses", () => {
    const script = readFileSync(new URL("../../../scripts/sitl.sh", import.meta.url), "utf8");
    const args = sitlDockerArgs(BASE);
    for (const flag of ["--defaults", "--wipe", "--serial0", "--speedup", "-I0", "--tmpfs"]) {
      expect(args).toContain(flag);
      expect(script).toContain(flag);
    }
    expect(script).toContain("/sitl:rw,mode=1777,size=64m");
    expect(script).toContain("--serial0 tcp:0 \\");
  });

  test("refuses names outside the project's prefix, host names and relative paths", () => {
    expect(() => sitlDockerArgs({ ...BASE, name: "sitl" })).toThrow(/drone-sim-/);
    expect(() => sitlDockerArgs({ ...BASE, fdmAddress: "localhost" })).toThrow(/IPv4/);
    expect(() => sitlDockerArgs({ ...BASE, paramFile: "params.parm" })).toThrow(/absolute/);
    expect(() => sitlDockerArgs({ ...BASE, speedup: 0 })).toThrow(/speedup/);
  });
});
