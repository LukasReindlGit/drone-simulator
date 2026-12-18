// The flight HUD's text: session state, flight mode, armed and the real-time factor. Pure, so it can
// be tested; `main.ts` puts the strings into the page.
import type { SessionMessage, SessionStateName, StateMessage } from "@drone-sim/protocol";

export interface HudText {
  connection: string;
  session: string;
  mode: string;
  armed: string;
  rtf: string;
  time: string;
}

const SESSION_LABEL: Record<SessionStateName, string> = {
  idle: "idle",
  starting: "starting",
  waiting_for_firmware: "waiting for firmware",
  flying: "flying",
  crashed: "crashed",
  failed: "failed",
};

export function hudText(
  connected: boolean,
  session: SessionMessage | undefined,
  state: StateMessage | undefined,
): HudText {
  const label = session === undefined ? "unknown" : SESSION_LABEL[session.state];
  return {
    connection: connected ? "connected" : "disconnected",
    session: session?.detail === undefined ? label : `${label}: ${session.detail}`,
    mode: session?.mode ?? "unknown",
    armed: session?.armed == null ? "unknown" : session.armed ? "armed" : "disarmed",
    rtf: state?.rtf == null ? "–" : `${state.rtf.toFixed(2)}×`,
    time: state === undefined ? "–" : `${state.t.toFixed(1)} s`,
  };
}
