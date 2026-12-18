// The flight HUD's text (#10, #22): altitude, speed, armed state, flight mode, session state, the
// real-time factor, the aero bake in use (#15) and a one-line hint at what to do next. Pure, so it
// can be tested; `main.ts` puts the strings into the page.
import type { AeroInfo, SessionMessage, SessionStateName, StateMessage } from "@drone-sim/protocol";
import { climbRate, groundSpeed } from "./flight-data.js";

export interface HudText {
  connection: string;
  session: string;
  mode: string;
  armed: string;
  rtf: string;
  time: string;
  altitude: string;
  speed: string;
  climb: string;
  /** Which aero bake the flight uses (#15), or that it is stale or missing. */
  aero: string;
  /** What the pilot should do now, or what the simulator is busy with. */
  hint: string;
}

/** "quick bake", "full bake", "quick bake, stale", "none (not baked)"; "–" before the host said. */
export function aeroText(aero: AeroInfo | undefined): string {
  if (aero === undefined) return "–";
  if (aero.level === "none") return "none (not baked)";
  return `${aero.level} bake${aero.stale ? ", stale" : ""}`;
}

const SESSION_LABEL: Record<SessionStateName, string> = {
  idle: "idle",
  starting: "starting",
  waiting_for_firmware: "waiting for firmware",
  flying: "flying",
  crashed: "crashed",
  failed: "failed",
};

/** The hint line: one instruction at a time, in the order a first flight needs them. */
export function hint(connected: boolean, session: SessionMessage | undefined): string {
  if (!connected) return "Connecting to the simulator…";
  if (session === undefined) return "Waiting for the simulator…";
  switch (session.state) {
    case "idle":
      return "Stopped. Press R to start a new flight.";
    case "starting":
    case "waiting_for_firmware":
      return "Starting the flight controller…";
    case "crashed":
      return `Crashed: ${session.detail ?? "hit the ground too hard"}. Press R to reset.`;
    case "failed":
      return `Something went wrong: ${session.detail ?? "unknown"}. Press R to restart.`;
    case "flying":
      if (session.armed === true) {
        return "W/S throttle (it stays where you leave it), Space holds height, 3 lands gently.";
      }
      if (session.ready_to_arm === true) return "Ready. Press Enter to arm, then W to climb.";
      return "Flight controller getting ready (pre-arm checks, GPS)…";
  }
}

export function hudText(
  connected: boolean,
  session: SessionMessage | undefined,
  state: StateMessage | undefined,
  /** Height of the aircraft's lowest point above the ground, m (`heightAboveGround`). */
  heightM?: number,
  /** From the aircraft message (#15). */
  aero?: AeroInfo,
): HudText {
  const label = session === undefined ? "unknown" : SESSION_LABEL[session.state];
  const vel = state?.vel_ned;
  return {
    connection: connected ? "connected" : "disconnected",
    session: session?.detail === undefined ? label : `${label}: ${session.detail}`,
    mode: session?.mode ?? "unknown",
    armed: session?.armed == null ? "unknown" : session.armed ? "armed" : "disarmed",
    rtf: state?.rtf == null ? "–" : `${state.rtf.toFixed(2)}×`,
    time: state === undefined ? "–" : `${state.t.toFixed(1)} s`,
    altitude: heightM === undefined ? "–" : `${heightM.toFixed(1)} m`,
    speed: vel === undefined ? "–" : `${groundSpeed(vel).toFixed(1)} m/s`,
    climb: vel === undefined ? "–" : signed(climbRate(vel), "m/s"),
    aero: aeroText(aero),
    hint: hint(connected, session),
  };
}

/** "+1.2 m/s", "−0.4 m/s"; rounding to 0.0 shows no sign. */
function signed(x: number, unit: string): string {
  const text = Math.abs(x).toFixed(1);
  if (text === "0.0") return `0.0 ${unit}`;
  return `${x > 0 ? "+" : "−"}${text} ${unit}`;
}
