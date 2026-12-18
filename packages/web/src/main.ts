// The page (#10, #11, #22): connects to the host's WebSocket and shows the aircraft live on the
// little map, with a chase camera, the HUD, the key bindings and the pilot input (gamepad or
// keyboard). R asks the host to start over on the pad; C switches the camera.
import {
  type AeroInfo,
  type AircraftMessage,
  encodeMessage,
  type HostMessage,
  PROTOCOL_VERSION,
  parseMessage,
  type SessionMessage,
  type StateMessage,
} from "@drone-sim/protocol";
import { PerspectiveCamera, Scene, WebGLRenderer } from "three";
import { AircraftView } from "./aircraft-view.js";
import { type AssistObservation, FlightAssist, isPlanePhase } from "./beginner.js";
import { type CameraView, cameraGoal, chaseTauS, follow, nextView, VIEW_LABEL } from "./camera.js";
import { nedToThree } from "./coords.js";
import { heading, heightAboveGround, tiltDeg as noseTiltDeg } from "./flight-data.js";
import { initialQuality, otherQuality, qualityLabel } from "./graphics.js";
import { hudText } from "./hud.js";
import { SnapshotBuffer } from "./interpolation.js";
import {
  BEGINNER_MAPPING,
  MAPPING,
  ownsKey,
  PILOT_RATE_HZ,
  PilotController,
  PilotMessageFactory,
  PLANE_MAPPING,
} from "./pilot-input.js";
import { type ColorName, css, GRAPHICS, type Quality } from "./theme.js";
import { setOutlineResolution } from "./toon.js";
import { TouchUi } from "./touch-ui.js";
import { World } from "./world.js";
import "./style.css";

/**
 * The host's WebSocket close codes (packages/host/src/gateway.ts): a newer login took over the
 * flight; the login ran out or logged out.
 */
const CLOSE_REPLACED = 4001;
const CLOSE_LOGGED_OUT = 4002;

/** What the end-to-end tests read; also handy in the browser's console. */
interface DebugInfo {
  /** The graphics quality in use (#41). */
  graphics: Quality;
  statesReceived: number;
  framesRendered: number;
  lastT: number | undefined;
  lastPosNed: readonly number[] | undefined;
  lastVelNed: readonly number[] | undefined;
  /** The flaps' angles in the newest state, rad (#35); undefined without flaps. */
  flapAngles: readonly number[] | undefined;
  /** The largest flap angle received so far, |rad|: the flaps did move. */
  maxFlapAngleRad: number;
  /** Height of the aircraft's lowest point above the ground, m, as the HUD shows it. */
  heightM: number | undefined;
  aircraft: string | undefined;
  /** The aero bake in use, from the aircraft message (#15). */
  aero: AeroInfo | undefined;
  session: SessionMessage | undefined;
  pilotMessagesSent: number;
  /** The throttle last sent (keyboard, gamepad or touch), 0..1. */
  throttle: number | undefined;
  camera: CameraView;
  resetsSent: number;
  /** WebSocket connections opened (a reset restarts the host: one more). */
  connections: number;
  /** Why the host ended the connection (remote mode: a newer login took over), if it did. */
  linkMessage: string | undefined;
  /** Beginner mode (the default) or the advanced controls. */
  beginner: boolean;
  /** The take-off assist's phase (beginner mode). */
  assistPhase: string;
  /** The status line the beginner screen shows. */
  assistText: string;
  /** Take-off and Land presses, by key or button. */
  takeOffsRequested: number;
  landsRequested: number;
}

// The page's CSS takes its colours from the palette (index.html uses only these variables).
const CSS_COLORS: readonly [string, ColorName][] = [
  ["--panel-solid", "uiPanel"],
  ["--text", "uiText"],
  ["--muted", "uiMuted"],
  ["--good", "uiGood"],
  ["--warn", "uiWarn"],
  ["--bad", "uiBad"],
  ["--accent", "aircraftAccent"],
  ["--sky", "skyZenith"],
  ["--horizon", "skyHorizon"],
];
for (const [variable, name] of CSS_COLORS) {
  document.documentElement.style.setProperty(variable, css(name));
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
  lastVelNed: undefined,
  flapAngles: undefined,
  maxFlapAngleRad: 0,
  heightM: undefined,
  aircraft: undefined,
  aero: undefined,
  session: undefined,
  pilotMessagesSent: 0,
  throttle: undefined,
  camera: "chase",
  resetsSent: 0,
  connections: 0,
  linkMessage: undefined,
  beginner: true,
  assistPhase: "idle",
  assistText: "",
  takeOffsRequested: 0,
  landsRequested: 0,
  graphics: "high",
};
window.__droneSim = debug;

const canvas = document.querySelector<HTMLCanvasElement>("#view");
if (canvas === null) throw new Error("the page has no #view canvas");
// preserveDrawingBuffer: the end-to-end test reads the pixels back.
const renderer = new WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true });
const scene = new Scene();
const world = new World(scene);
const view = new AircraftView();
scene.add(view.group);
world.addCaster(view.group);
// Near plane 0.1 m: close enough for the chase camera, far enough for a coarse depth buffer.
const camera = new PerspectiveCamera(55, 1, 0.1, 1500);

let buffer = new SnapshotBuffer();
let session: SessionMessage | undefined;
let aero: AeroInfo | undefined;
let connected = false;
let resetting = false;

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
  altitude: field("hud-altitude"),
  speed: field("hud-speed"),
  climb: field("hud-climb"),
  aero: field("hud-aero"),
  hint: field("hud-hint"),
};
const cameraLabel = field("camera-label");

/** What the take-off assist reads of the flight. */
function observation(): AssistObservation {
  return {
    flying: session?.state === "flying",
    readyToArm: session?.ready_to_arm === true,
    armed: session?.armed ?? null,
    mode: session?.mode ?? null,
    heightM: debug.heightM,
    tiltDeg: buffer.latest === undefined ? undefined : noseTiltDeg(buffer.latest.q_ned_frd),
    manualClimb: controller.manualClimb,
  };
}

function updateHud(): void {
  const text = hudText(connected, session, buffer.latest, debug.heightM, aero);
  // Beginner mode: plain progress text (a crash, a lost link or a reset still say what they must).
  const o = observation();
  debug.assistPhase = assist.phase;
  debug.assistText = assist.text(o);
  if (beginner && connected && o.flying) text.hint = debug.assistText;
  if (resetting) text.hint = "Resetting: a fresh flight controller on the pad…";
  if (debug.linkMessage !== undefined) text.hint = debug.linkMessage;
  document.body.dataset.link = debug.linkMessage === undefined ? "ok" : "busy";
  for (const key of Object.keys(hud) as (keyof typeof hud)[]) {
    if (hud[key].textContent !== text[key]) hud[key].textContent = text[key];
  }
  document.body.dataset.session = session?.state ?? "unknown";
  document.body.dataset.armed = String(session?.armed === true);
  document.body.dataset.ready = String(session?.ready_to_arm === true);
  document.body.dataset.phase = assist.phase;
  // Take off only from the ground, and not waiting for "ready to arm": a firmware sitting in QLAND
  // (after a failsafe) is not armable until Take off has selected the hover mode. Land only once
  // the motors have been asked to start.
  for (const button of [beginnerUi.takeoff, touchFlight.takeoff]) {
    button.disabled = assist.phase !== "idle" || !o.flying;
  }
  for (const button of [beginnerUi.land, touchFlight.land]) {
    button.disabled = assist.phase === "idle" || assist.phase === "landing";
  }
  // Fly like a plane from the hover; Hover from plane flight and the way to it.
  const planeNow = isPlanePhase(assist.phase);
  for (const button of [beginnerUi.plane, touchFlight.plane]) {
    button.disabled = assist.phase !== "hovering" || !o.flying;
    button.hidden = planeNow;
  }
  for (const button of [beginnerUi.hover, touchFlight.hover]) {
    button.disabled = !planeNow || assist.phase === "returning";
    button.hidden = !planeNow;
  }
  document.body.dataset.plane = String(assist.phase === "plane" || assist.phase === "tipping");
  syncBeginnerKeys(planeNow);
  touchLabels(beginner, planeNow);
  // The first-visit hint stays until the first take-off.
  beginnerUi.first.hidden = seenFirstTakeOff;
  touchFlight.first.hidden = seenFirstTakeOff;
}

function onMessage(m: HostMessage): void {
  switch (m.type) {
    case "state":
      buffer.push(m as StateMessage, performance.now());
      debug.statesReceived++;
      debug.lastT = m.t;
      debug.lastPosNed = m.pos_ned;
      debug.lastVelNed = m.vel_ned;
      debug.flapAngles = m.flap_angles;
      debug.maxFlapAngleRad = Math.max(
        debug.maxFlapAngleRad,
        ...(m.flap_angles ?? []).map((a) => Math.abs(a)),
      );
      break;
    case "session":
      session = m;
      debug.session = m;
      controller.setFirmwareArmed(m.armed === true);
      break;
    case "aircraft":
      view.setAircraft(m as AircraftMessage);
      world.addCaster(view.group);
      debug.aircraft = m.name;
      aero = m.aero;
      debug.aero = m.aero;
      break;
  }
  updateHud();
}

// Pilot input: gamepad or keyboard, sent at about 50 Hz while connected. A timer, not the
// animation frame: it keeps going when the page is hidden (browsers throttle it to about 1 Hz
// there, and the host then treats the silence as a lost pilot link, as it should).
const controller = new PilotController();
const messages = new PilotMessageFactory();
// Two on-screen sticks, on touch devices or when the pilot switches them on (#26).
const touchUi = new TouchUi();
let socket: WebSocket | undefined;

// Beginner mode (#32) is the default; the advanced switch is remembered.
const ADVANCED_KEY = "drone-sim-advanced";
const SEEN_KEY = "drone-sim-took-off";
const store = {
  get(key: string): string | null {
    try {
      return localStorage.getItem(key);
    } catch {
      return null; // Storage may be blocked (private mode): the defaults apply.
    }
  },
  set(key: string, value: string): void {
    try {
      localStorage.setItem(key, value);
    } catch {
      // Not remembered.
    }
  },
};
const assist = new FlightAssist();
let beginner = store.get(ADVANCED_KEY) !== "on";
/** The pilot has taken off once: the first-visit hint goes away for good. */
let seenFirstTakeOff = store.get(SEEN_KEY) === "yes";
const beginnerUi = {
  takeoff: field("takeoff-button") as HTMLButtonElement,
  land: field("land-button") as HTMLButtonElement,
  plane: field("plane-button") as HTMLButtonElement,
  hover: field("hover-button") as HTMLButtonElement,
  first: field("beginner-first"),
  mapping: field("beginner-mapping"),
};
const touchFlight = {
  takeoff: field("touch-takeoff") as HTMLButtonElement,
  land: field("touch-land") as HTMLButtonElement,
  plane: field("touch-plane") as HTMLButtonElement,
  hover: field("touch-hover") as HTMLButtonElement,
  first: field("touch-first"),
};
const advancedToggle = field("advanced-toggle");

/** The on-screen sticks' labels: what they do in this layout and, in plane flight, as a plane. */
function touchLabels(beginnerOn: boolean, plane: boolean): void {
  field("touch-left-label").textContent = !beginnerOn
    ? "THROTTLE · YAW"
    : plane
      ? "SPEED"
      : "UP / DOWN · TURN";
  field("touch-right-label").textContent = !beginnerOn
    ? "PITCH · ROLL"
    : plane
      ? "STEER · DIVE / CLIMB"
      : "MOVE";
}

function setBeginner(on: boolean): void {
  beginner = on;
  debug.beginner = on;
  controller.beginner = on;
  touchUi.sticks.sprung = on;
  if (!on) assist.reset();
  document.body.dataset.beginner = String(on);
  advancedToggle.textContent = `Advanced controls: ${on ? "off" : "on"}`;
  advancedToggle.setAttribute("aria-pressed", String(!on));
  touchLabels(on, isPlanePhase(assist.phase));
  updateHud();
}
advancedToggle.addEventListener("click", () => {
  // Switching to advanced in the air: the throttle stays at "hold height" instead of dropping to 0
  // (beginner mode never moved the advanced throttle). On the ground it stays low, to arm.
  if (beginner && (debug.heightM ?? 0) > 0.15) {
    controller.holdThrottle();
    touchUi.sticks.holdThrottle();
  }
  setBeginner(!beginner);
  store.set(ADVANCED_KEY, beginner ? "off" : "on");
});

function takeOff(): void {
  if (!beginner) return;
  debug.takeOffsRequested++;
  assist.takeOff();
  if (assist.phase === "starting") {
    seenFirstTakeOff = true;
    store.set(SEEN_KEY, "yes");
  }
  updateHud();
}
function land(): void {
  if (!beginner) return;
  debug.landsRequested++;
  assist.land();
  updateHud();
}
for (const button of [beginnerUi.takeoff, touchFlight.takeoff]) {
  button.addEventListener("click", takeOff);
}
for (const button of [beginnerUi.land, touchFlight.land]) button.addEventListener("click", land);
function flyLikeAPlane(): void {
  if (!beginner) return;
  assist.flyLikeAPlane();
  updateHud();
}
function backToHover(): void {
  if (!beginner) return;
  assist.hover();
  updateHud();
}
for (const button of [beginnerUi.plane, touchFlight.plane]) {
  button.addEventListener("click", flyLikeAPlane);
}
for (const button of [beginnerUi.hover, touchFlight.hover]) {
  button.addEventListener("click", backToHover);
}
/** The key table of the beginner screen: the hover keys, or the plane keys while flying as a plane. */
let keysShown: boolean | undefined;
function syncBeginnerKeys(plane: boolean): void {
  if (keysShown === plane) return;
  keysShown = plane;
  beginnerUi.mapping.replaceChildren();
  for (const row of plane ? PLANE_MAPPING : BEGINNER_MAPPING) {
    const tr = document.createElement("tr");
    const keys = document.createElement("td");
    for (const [i, key] of row.keyboard.split(" / ").entries()) {
      if (i > 0) keys.append(" ");
      const kbd = document.createElement("kbd");
      kbd.textContent = key;
      keys.append(kbd);
    }
    const what = document.createElement("td");
    what.textContent = row.control;
    tr.append(keys, what);
    beginnerUi.mapping.append(tr);
  }
}
const pilotUi = {
  source: field("pilot-source"),
  throttle: field("throttle-fill"),
  throttleText: field("throttle-text"),
  arm: field("pilot-arm"),
  disarm: field("pilot-disarm"),
  modes: field("pilot-modes"),
  mapping: field("pilot-mapping"),
};

for (const row of MAPPING) {
  const tr = document.createElement("tr");
  const keys = document.createElement("td");
  for (const [i, key] of row.keyboard.split(" / ").entries()) {
    if (i > 0) keys.append(" ");
    const kbd = document.createElement("kbd");
    kbd.textContent = key;
    keys.append(kbd);
  }
  const what = document.createElement("td");
  what.textContent = row.control;
  const pad = document.createElement("td");
  pad.className = "pad";
  pad.textContent = row.gamepad;
  tr.append(keys, what, pad);
  pilotUi.mapping.append(tr);
}
const touchButtons = {
  arm: field("touch-arm"),
  disarm: field("touch-disarm"),
  modes: field("touch-modes"),
};
// The panel's buttons and the touch layout's act on the same switches.
for (const [arm, disarm] of [
  [pilotUi.arm, pilotUi.disarm],
  [touchButtons.arm, touchButtons.disarm],
] as const) {
  arm.addEventListener("click", () => controller.setArmed(true));
  disarm.addEventListener("click", () => controller.setArmed(false));
}
for (const group of [pilotUi.modes, touchButtons.modes]) {
  for (const button of group.querySelectorAll<HTMLButtonElement>("button")) {
    button.addEventListener("click", () => controller.setMode(Number(button.dataset.mode)));
  }
}
field("touch-camera").addEventListener("click", () => switchCamera());

// Graphics quality (#41): high has the sun's shadow map, low the blob under the aircraft. Default
// high on desktop and low on touch devices; the choice is remembered.
let quality = initialQuality(
  store.get(GRAPHICS.storageKey),
  window.matchMedia("(pointer: coarse)").matches,
);
function applyQuality(): void {
  debug.graphics = quality;
  world.setQuality(quality, renderer);
  for (const id of ["graphics-button", "touch-graphics"]) {
    field(id).textContent = id === "graphics-button" ? qualityLabel(quality) : `Gfx: ${quality}`;
  }
}
function switchQuality(): void {
  quality = otherQuality(quality);
  store.set(GRAPHICS.storageKey, quality);
  applyQuality();
}
field("graphics-button").addEventListener("click", switchQuality);
field("touch-graphics").addEventListener("click", switchQuality);
applyQuality();
field("touch-reset").addEventListener("click", () => reset());

let cameraView: CameraView = "chase";
function switchCamera(): void {
  cameraView = nextView(cameraView);
  debug.camera = cameraView;
  cameraLabel.textContent = VIEW_LABEL[cameraView];
  snapCamera = true;
}
cameraLabel.textContent = VIEW_LABEL[cameraView];

/** Asks the host to start over: it restarts, so the page reconnects to a fresh flight. */
function reset(): void {
  if (socket?.readyState !== WebSocket.OPEN) return;
  socket.send(encodeMessage({ v: PROTOCOL_VERSION, type: "reset" }));
  debug.resetsSent++;
  controller.resetSwitches();
  assist.reset();
  touchUi.sticks.resetThrottle();
  resetting = true;
  updateHud();
  // A host that does not restart (one without resets) must not leave the page silent for good.
  const at = debug.connections;
  setTimeout(() => {
    if (debug.connections === at) resetting = false;
  }, 15_000);
}

window.addEventListener("keydown", (e) => {
  if (e.ctrlKey || e.altKey || e.metaKey) return;
  if (ownsKey(e.code)) e.preventDefault();
  if (e.repeat) return;
  if (e.code === "KeyC") switchCamera();
  else if (e.code === "KeyR") reset();
  else if (e.code === "KeyT") takeOff();
  else if (e.code === "KeyL") land();
  else if (e.code === "KeyF") flyLikeAPlane();
  else if (e.code === "KeyH") backToHover();
  controller.keyDown(e.code);
});
window.addEventListener("keyup", (e) => controller.keyUp(e.code));
window.addEventListener("blur", () => controller.releaseKeys());

let lastPilotMs = performance.now();
function sendPilot(): void {
  const now = performance.now();
  const dtS = Math.min(0.2, (now - lastPilotMs) / 1000);
  lastPilotMs = now;
  const touch = touchUi.on
    ? { ...touchUi.sticks.value(), active: touchUi.sticks.active }
    : undefined;
  if (beginner) {
    // The take-off assist moves the arm and mode switches and the climb; a pilot pushing up or
    // down (W/S, the left stick) always wins.
    const actions = assist.update(observation(), dtS);
    if (actions.modeSwitch !== undefined) controller.setMode(actions.modeSwitch);
    if (actions.arm !== undefined) controller.setArmed(actions.arm);
    controller.assistThrottle = assist.throttle(debug.heightM);
    controller.planeFlight = assist.phase === "plane" || assist.phase === "tipping";
  }
  const input = controller.read(navigator.getGamepads(), dtS, touch);
  if (input === undefined) {
    // The gamepad went away: send nothing, so the host's failsafe takes over.
    pilotUi.source.textContent = "gamepad lost: press a key to fly with the keyboard";
    return;
  }
  debug.throttle = input.throttle;
  pilotUi.source.textContent = controller.source;
  pilotUi.throttle.style.height = `${Math.round(input.throttle * 100)}%`;
  pilotUi.throttleText.textContent = `${Math.round(input.throttle * 100)}%`;
  touchUi.render();
  for (const [arm, disarm] of [
    [pilotUi.arm, pilotUi.disarm],
    [touchButtons.arm, touchButtons.disarm],
  ] as const) {
    arm.dataset.active = String(input.buttons.arm);
    disarm.dataset.active = String(!input.buttons.arm);
  }
  for (const group of [pilotUi.modes, touchButtons.modes]) {
    for (const button of group.querySelectorAll<HTMLButtonElement>("button")) {
      button.dataset.active = String(Number(button.dataset.mode) === input.buttons.mode);
    }
  }
  if (socket?.readyState === WebSocket.OPEN && !resetting) {
    socket.send(messages.next(input));
    debug.pilotMessagesSent++;
  }
}
setInterval(sendPilot, 1000 / PILOT_RATE_HZ);

function connect(): void {
  // Relative: under a path prefix (/sim/) the socket is /sim/ws.
  const url = new URL("ws", location.href);
  url.protocol = url.protocol === "https:" ? "wss:" : "ws:";
  const ws = new WebSocket(url);
  socket = ws;
  ws.addEventListener("open", () => {
    connected = true;
    debug.linkMessage = undefined;
    debug.connections++;
    // A new connection may be a new host (after a reset): its flight starts over.
    buffer = new SnapshotBuffer();
    resetting = false;
    snapCamera = true;
    updateHud();
  });
  ws.addEventListener("message", (event) => {
    if (typeof event.data !== "string") return;
    try {
      const m = parseMessage(event.data);
      if (m.type !== "pilot" && m.type !== "reset") onMessage(m);
    } catch (e) {
      console.error("bad message from the host", e);
    }
  });
  ws.addEventListener("close", (event) => {
    connected = false;
    if (event.code === CLOSE_REPLACED) {
      // A newer login took over (one shared password: every login is the owner).
      debug.linkMessage =
        "You were replaced: this login flies in another window now. Reload this page to fly here.";
      updateHud();
      return;
    }
    if (event.code === CLOSE_LOGGED_OUT) {
      // The login ran out or logged out (in another tab, too): back to the login page.
      location.assign("login");
      return;
    }
    debug.linkMessage = undefined;
    updateHud();
    // The host may restart (a reset does that): try again.
    setTimeout(connect, 500);
  });
}

/** In remote mode (`auth` says so) the page offers a logout. */
function showLogout(): void {
  fetch("auth", { cache: "no-store" })
    .then((r) => (r.ok ? (r.json() as Promise<{ remote?: boolean }>) : undefined))
    .then(
      (a) => {
        if (a?.remote !== true) return;
        field("logout").hidden = false;
        field("touch-logout").hidden = false;
      },
      () => {},
    );
}

function resize(): void {
  const w = canvas?.clientWidth ?? 1;
  const h = canvas?.clientHeight ?? 1;
  const ratio = Math.min(window.devicePixelRatio, 2);
  renderer.setPixelRatio(ratio);
  renderer.setSize(w, h, false);
  setOutlineResolution(w * ratio, h * ratio, ratio);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}

let cameraPosition: [number, number, number] = [0, 2, 8];
let cameraTarget: [number, number, number] = [0, 0.5, 0];
let lastHeading: [number, number] = [1, 0];
/** Jump the camera to its goal on the next frame (new view, new flight) instead of gliding. */
let snapCamera = true;
let lastFrameMs = performance.now();
let lastHudMs = 0;

function frame(): void {
  const now = performance.now();
  const dtS = Math.min(0.1, (now - lastFrameMs) / 1000);
  lastFrameMs = now;
  const pose = buffer.pose(now);
  if (pose !== undefined) {
    view.setPose(pose, dtS);
    const heightM = heightAboveGround(pose.posNed, pose.qNedFrd, view.pointsFromCg);
    debug.heightM = heightM;
    const at = nedToThree(pose.posNed);
    world.follow(at, heightM, view.radiusM);
    lastHeading = heading(pose.qNedFrd) ?? lastHeading;
    const speedMps = Math.hypot(...(buffer.latest?.vel_ned ?? [0, 0, 0]));
    const goal = cameraGoal(cameraView, at, lastHeading, view.radiusM, speedMps);
    const k = snapCamera ? 0 : 1;
    cameraPosition = follow(
      cameraPosition,
      goal.position,
      dtS,
      cameraView === "chase" || cameraView === "side" ? chaseTauS(speedMps) * k : 0,
    );
    cameraTarget = follow(cameraTarget, goal.target, dtS, 0.08 * k);
    snapCamera = false;
  }
  camera.position.set(...cameraPosition);
  camera.lookAt(...cameraTarget);
  world.update(dtS);
  renderer.render(scene, camera);
  debug.framesRendered++;
  if (now - lastHudMs > 100) {
    lastHudMs = now;
    updateHud();
  }
  requestAnimationFrame(frame);
}

window.addEventListener("resize", resize);
resize();
setBeginner(beginner);
showLogout();
connect();
requestAnimationFrame(frame);
