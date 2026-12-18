// A firmware that a script has started (scripts/fly.sh, #22), not the host: ArduPlane SITL in its
// container, sharing this process's network namespace. The JSON link listens on the address SITL
// sends its servo packets to, and the MAVLink TCP connection both reports the firmware's status and
// witnesses the process: the operating system closes a dead process's sockets, so a close the host
// did not ask for means SITL is gone (the session's `sitl_exited`).
import { readFileSync } from "node:fs";
import {
  ArduPilotJsonLink,
  type FirmwareExit,
  type FirmwareInstance,
  formatParamFile,
  MavlinkStatusClient,
  type OutputMap,
  type ParamSet,
} from "@drone-sim/firmware-ardupilot";
import type { FirmwareLauncher } from "./session.js";

export interface ExternalSitlOptions {
  /** Where SITL runs, and where the link listens: 127.0.0.1 in a shared network namespace. */
  address: string;
  /** SITL's MAVLink TCP port (SERIAL0). Default 5760. */
  mavlinkPort?: number;
  /** The link's timeout, ms. Default 5000. */
  linkTimeoutMs?: number;
  /**
   * The parameter file the script started SITL with. The launch fails unless it holds exactly the
   * parameter set the profile makes for the aircraft, so SITL never flies another aircraft's tune.
   */
  paramFile?: string;
}

export class ExternalSitlLauncher implements FirmwareLauncher {
  /** The MAVLink status of the running firmware; undefined before the first launch. */
  mav: MavlinkStatusClient | undefined;

  constructor(private readonly o: ExternalSitlOptions) {}

  async launch(params: ParamSet, outputs: OutputMap): Promise<FirmwareInstance> {
    if (this.o.paramFile !== undefined) {
      const text = readFileSync(this.o.paramFile, "utf8");
      if (!text.endsWith(formatParamFile(params))) {
        throw new Error(
          `SITL was started with ${this.o.paramFile}, which is not the parameter set the profile makes for this aircraft`,
        );
      }
    }
    const link = await ArduPilotJsonLink.open({
      address: this.o.address,
      outputMap: outputs,
      timeoutMs: this.o.linkTimeoutMs ?? 5000,
    });
    let mav: MavlinkStatusClient;
    try {
      mav = await MavlinkStatusClient.connect(this.o.address, this.o.mavlinkPort ?? 5760);
    } catch (e) {
      await link.close();
      throw e;
    }
    this.mav = mav;
    const exited = mav.closed.then(
      ({ byUs }): FirmwareExit => ({
        code: null,
        signal: null,
        detail: byUs ? "stopped by the session" : "SITL closed its MAVLink connection",
      }),
    );
    return {
      link,
      exited,
      async stop() {
        mav.close();
        await link.close();
      },
    };
  }
}
