// How the session starts ArduPlane SITL in its pinned Docker image (docker/sitl): the same
// container and flags as `scripts/sitl.sh start`, except that the container runs in the foreground,
// so the process that runs it lives exactly as long as SITL does. Its exit is the session's
// "SITL exited" (docs/07-architecture.md section 8). Flags: docs/07-architecture.md section 14.

export interface SitlDockerOptions {
  /** Image tag, as `scripts/sitl.sh image` prints it. */
  image: string;
  /** Container name. Must start with `drone-sim-`, like every container of this project. */
  name: string;
  /** Absolute path of the parameter file on the Docker host; mounted read-only as the defaults. */
  paramFile: string;
  /** IPv4 address SITL sends its servo packets to (UDP port 9002): where the link listens. */
  fdmAddress: string;
  /** SITL `--speedup`. 1 for real time; free-run needs more, or SITL paces itself. Default 1. */
  speedup?: number;
  /** Docker network to attach to. Default: Docker's default bridge. */
  network?: string;
  /** Publish SITL's MAVLink TCP port (SERIAL0, 5760) on 127.0.0.1 at this port. */
  mavlinkPort?: number;
}

const IPV4 = /^\d{1,3}\.\d{1,3}\.\d{1,3}\.\d{1,3}$/;

/** Arguments for `docker` that run SITL in the foreground. Throws for a bad name or address. */
export function sitlDockerArgs(o: SitlDockerOptions): string[] {
  if (!o.name.startsWith("drone-sim-")) {
    throw new RangeError(`container name must start with drone-sim-: ${o.name}`);
  }
  // SITL does not resolve host names (SITL_cmdline.cpp): the JSON target must be dotted IPv4.
  if (!IPV4.test(o.fdmAddress)) {
    throw new RangeError(`fdmAddress must be an IPv4 address: ${o.fdmAddress}`);
  }
  if (!o.paramFile.startsWith("/")) {
    throw new RangeError(`paramFile must be an absolute path: ${o.paramFile}`);
  }
  const speedup = o.speedup ?? 1;
  if (!(speedup > 0)) throw new RangeError(`speedup must be positive: ${speedup}`);
  return [
    "run",
    "--rm",
    "--init",
    "--name",
    o.name,
    "--cpus",
    "1",
    "--memory",
    "512m",
    "--read-only",
    "--tmpfs",
    "/sitl:rw,mode=1777,size=64m",
    "--volume",
    `${o.paramFile}:/params/defaults.parm:ro`,
    ...(o.network === undefined ? [] : ["--network", o.network]),
    ...(o.mavlinkPort === undefined ? [] : ["--publish", `127.0.0.1:${o.mavlinkPort}:5760/tcp`]),
    o.image,
    "--model",
    `JSON:${o.fdmAddress}`,
    "--defaults",
    "/params/defaults.parm",
    "--wipe",
    // tcp:0 without :wait, so SITL starts without a ground station connected.
    "--serial0",
    "tcp:0",
    "--speedup",
    String(speedup),
    "-I0",
  ];
}
