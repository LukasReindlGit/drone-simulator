// The page: connects to the host's WebSocket, shows the aircraft live and the HUD.
import {
  type AircraftMessage,
  type HostMessage,
  parseMessage,
  type SessionMessage,
  type StateMessage,
} from "@drone-sim/protocol";
import {
  AmbientLight,
  Color,
  DirectionalLight,
  GridHelper,
  PerspectiveCamera,
  Scene,
  Vector3,
  WebGLRenderer,
} from "three";
import { AircraftView } from "./aircraft-view.js";
import { nedToThree } from "./coords.js";
import { hudText } from "./hud.js";
import { SnapshotBuffer } from "./interpolation.js";
import { MAPPING, PILOT_RATE_HZ, PilotController, PilotMessageFactory } from "./pilot-input.js";

/** What the end-to-end test reads; also handy in the browser's console. */
interface DebugInfo {
  statesReceived: number;
  framesRendered: number;
  lastT: number | undefined;
  lastPosNed: readonly number[] | undefined;
  aircraft: string | undefined;
  pilotMessagesSent: number;
}

declare global {
  interface Window {
    __droneSim?: DebugInfo;
  }
}

const debug: DebugInfo = {
  statesReceived: 0,
  framesRendered: 0,
  lastT: undefined,
  lastPosNed: undefined,
  aircraft: undefined,
  pilotMessagesSent: 0,
};
window.__droneSim = debug;

const canvas = document.querySelector<HTMLCanvasElement>("#view");
if (canvas === null) throw new Error("the page has no #view canvas");
// preserveDrawingBuffer: the end-to-end test reads the pixels back.
const renderer = new WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true });
const scene = new Scene();
scene.background = new Color(0x15202b);
scene.add(new AmbientLight(0xffffff, 0.8));
const sun = new DirectionalLight(0xffffff, 2);
sun.position.set(2, 5, 3);
scene.add(sun);
// The ground is the plane NED down = 0, which is y = 0 in the render world.
scene.add(new GridHelper(40, 40, 0x6b7c8f, 0x2f3d4c));
const camera = new PerspectiveCamera(50, 1, 0.01, 500);

const view = new AircraftView();
scene.add(view.group);
const buffer = new SnapshotBuffer();
let session: SessionMessage | undefined;
let connected = false;

const field = (id: string): HTMLElement => {
  const el = document.getElementById(id);
  if (el === null) throw new Error(`the page has no #${id}`);
  return el;
};
const hud = {
  connection: field("hud-connection"),
  session: field("hud-session"),
  mode: field("hud-mode"),
  armed: field("hud-armed"),
  rtf: field("hud-rtf"),
  time: field("hud-time"),
};

function updateHud(): void {
  const text = hudText(connected, session, buffer.latest);
  for (const key of Object.keys(hud) as (keyof typeof hud)[]) {
    hud[key].textContent = text[key];
  }
  document.body.dataset.session = session?.state ?? "unknown";
}

function onMessage(m: HostMessage): void {
  switch (m.type) {
    case "state":
      buffer.push(m as StateMessage, performance.now());
      debug.statesReceived++;
      debug.lastT = m.t;
      debug.lastPosNed = m.pos_ned;
      break;
    case "session":
      session = m;
      break;
    case "aircraft":
      view.setAircraft(m as AircraftMessage);
      debug.aircraft = m.name;
      break;
  }
  updateHud();
}

// Pilot input: gamepad or keyboard, sent at about 50 Hz while connected. A timer, not the
// animation frame: it keeps going when the page is hidden (browsers throttle it to about 1 Hz
// there, and the host then treats the silence as a lost pilot link, as it should).
const controller = new PilotController();
const messages = new PilotMessageFactory();
let socket: WebSocket | undefined;
const pilotUi = {
  source: field("pilot-source"),
  sticks: field("pilot-sticks"),
  arm: field("pilot-arm"),
  disarm: field("pilot-disarm"),
  modes: field("pilot-modes"),
  mapping: field("pilot-mapping"),
};

for (const row of MAPPING) {
  const tr = document.createElement("tr");
  for (const text of [row.control, row.gamepad, row.keyboard]) {
    const td = document.createElement("td");
    td.textContent = text;
    tr.append(td);
  }
  pilotUi.mapping.append(tr);
}
pilotUi.arm.addEventListener("click", () => controller.setArmed(true));
pilotUi.disarm.addEventListener("click", () => controller.setArmed(false));
for (const button of pilotUi.modes.querySelectorAll<HTMLButtonElement>("button")) {
  button.addEventListener("click", () => controller.setMode(Number(button.dataset.mode)));
}
window.addEventListener("keydown", (e) => {
  if (e.repeat || e.ctrlKey || e.altKey || e.metaKey) return;
  if (controller.keyDown(e.code)) e.preventDefault();
});
window.addEventListener("keyup", (e) => controller.keyUp(e.code));
window.addEventListener("blur", () => controller.releaseKeys());

function sendPilot(): void {
  const input = controller.read(navigator.getGamepads());
  if (input === undefined) {
    // The gamepad went away: send nothing, so the host's failsafe takes over.
    pilotUi.source.textContent = "gamepad lost (press a key to fly with the keyboard)";
    pilotUi.sticks.textContent = "no input sent";
    return;
  }
  const pct = (x: number) => `${Math.round(x * 100)}`.padStart(4);
  pilotUi.source.textContent = controller.source;
  pilotUi.sticks.textContent = `thr${pct(input.throttle)} yaw${pct(input.yaw)} pit${pct(input.pitch)} rol${pct(input.roll)} %`;
  pilotUi.arm.dataset.active = String(input.buttons.arm);
  pilotUi.disarm.dataset.active = String(!input.buttons.arm);
  for (const button of pilotUi.modes.querySelectorAll<HTMLButtonElement>("button")) {
    button.dataset.active = String(Number(button.dataset.mode) === input.buttons.mode);
  }
  if (socket?.readyState === WebSocket.OPEN) {
    socket.send(messages.next(input));
    debug.pilotMessagesSent++;
  }
}
setInterval(sendPilot, 1000 / PILOT_RATE_HZ);

function connect(): void {
  const url = new URL("/ws", location.href);
  url.protocol = url.protocol === "https:" ? "wss:" : "ws:";
  const ws = new WebSocket(url);
  socket = ws;
  ws.addEventListener("open", () => {
    connected = true;
    updateHud();
  });
  ws.addEventListener("message", (event) => {
    if (typeof event.data !== "string") return;
    try {
      const m = parseMessage(event.data);
      if (m.type !== "pilot") onMessage(m);
    } catch (e) {
      console.error("bad message from the host", e);
    }
  });
  ws.addEventListener("close", () => {
    connected = false;
    updateHud();
    // The host may restart: try again.
    setTimeout(connect, 1000);
  });
}

function resize(): void {
  const w = canvas?.clientWidth ?? 1;
  const h = canvas?.clientHeight ?? 1;
  renderer.setPixelRatio(window.devicePixelRatio);
  renderer.setSize(w, h, false);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}

function frame(): void {
  const pose = buffer.pose(performance.now());
  if (pose !== undefined) {
    view.setPose(pose);
    // A fixed viewpoint south-east of the aircraft and a little above, looking at it: far enough
    // to see the whole airframe, whatever its size.
    const target = new Vector3(...nedToThree(pose.posNed));
    const d = view.radiusM * 5;
    camera.position.set(target.x + d, target.y + d * 0.5, target.z + d);
    camera.lookAt(target);
  } else {
    camera.position.set(2, 2, 3);
    camera.lookAt(0, 0.5, 0);
  }
  renderer.render(scene, camera);
  debug.framesRendered++;
  requestAnimationFrame(frame);
}

window.addEventListener("resize", resize);
resize();
updateHud();
connect();
requestAnimationFrame(frame);
