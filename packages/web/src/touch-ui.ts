// The touch controls in the page (#26): two floating thumb sticks, fed from Pointer Events into
// `TouchSticks` (touch-sticks.ts, where the mapping lives and is tested). This file is only the
// DOM glue; the end-to-end test (packages/host/src/touch-browser.test.ts) drives it with real
// multi-touch events in a headless Chromium.
import {
  requestImmersive,
  STICK_RADIUS_PX,
  type StickName,
  TouchSticks,
  touchUiDefault,
} from "./touch-sticks.js";

const STORAGE_KEY = "drone-sim-touch-ui";
/** Where a resting stick sits, from the screen edge and the bottom, CSS px. */
const REST_INSET_PX = 110;

const element = (id: string): HTMLElement => {
  const el = document.getElementById(id);
  if (el === null) throw new Error(`the page has no #${id}`);
  return el;
};

export class TouchUi {
  readonly sticks = new TouchSticks();
  private enabled: boolean;
  private readonly root = element("touch");
  private readonly toggle = element("touch-toggle");
  private immersive = false;

  constructor() {
    let saved: boolean | undefined;
    try {
      const v = localStorage.getItem(STORAGE_KEY);
      saved = v === null ? undefined : v === "on";
    } catch {
      // Storage may be blocked (private mode): the default applies.
    }
    this.enabled = touchUiDefault({
      coarsePointer: window.matchMedia("(pointer: coarse)").matches,
      maxTouchPoints: navigator.maxTouchPoints,
      saved,
    });
    this.apply();
    this.toggle.addEventListener("click", () => {
      this.setEnabled(!this.enabled);
      try {
        localStorage.setItem(STORAGE_KEY, this.enabled ? "on" : "off");
      } catch {
        // Not remembered.
      }
    });
    for (const name of ["left", "right"] as const) this.listen(name);
    // Whatever takes the page away from the pilot's thumbs: neutral sticks. The host's own rules
    // (no message for 0.5 s: failsafe) apply to a page that stops sending, as before.
    const lose = (): void => this.sticks.releaseAll();
    document.addEventListener("visibilitychange", () => {
      if (document.hidden) lose();
      else if (this.immersive) void this.requestWakeLock();
    });
    window.addEventListener("blur", lose);
    window.addEventListener("pagehide", lose);
    window.addEventListener("orientationchange", lose);
    // Rotation: the layout flips and the thumbs are somewhere else. (Not every `resize`: the
    // browser's toolbars and full screen resize the page while the fingers stay.)
    window.matchMedia("(orientation: portrait)").addEventListener("change", lose);
    // No scrolling, pinch or text selection while flying, whatever the browser would do.
    for (const type of ["gesturestart", "gesturechange", "contextmenu", "selectstart"]) {
      document.addEventListener(type, (e) => this.enabled && e.preventDefault());
    }
  }

  /** Whether the touch controls are on (and so fly when there is no gamepad). */
  get on(): boolean {
    return this.enabled;
  }

  setEnabled(on: boolean): void {
    this.enabled = on;
    if (!on) this.sticks.releaseAll();
    this.apply();
  }

  private apply(): void {
    this.root.hidden = !this.enabled;
    document.body.dataset.touch = String(this.enabled);
    this.toggle.textContent = this.enabled ? "Touch controls: on" : "Touch controls: off";
  }

  private listen(name: StickName): void {
    const zone = element(`touch-${name}`);
    zone.addEventListener("pointerdown", (e) => {
      if (!this.enabled) return;
      e.preventDefault();
      if (!this.sticks.grab(name, e.pointerId, e.clientX, e.clientY)) return;
      // The finger keeps the stick when it slides off the zone (or off the screen's edge).
      zone.setPointerCapture(e.pointerId);
    });
    // Browsers count a touch as a user gesture when it ends, not when it starts.
    zone.addEventListener("pointerup", () => void this.startImmersive());
    zone.addEventListener("pointermove", (e) => {
      this.sticks.move(e.pointerId, e.clientX, e.clientY);
    });
    for (const type of ["pointerup", "pointercancel", "lostpointercapture"]) {
      zone.addEventListener(type, (e) => this.sticks.release((e as PointerEvent).pointerId));
    }
  }

  /** Full screen and screen wake lock, on the first touch (they need a user gesture). */
  private async startImmersive(): Promise<void> {
    if (this.immersive) return;
    this.immersive = true;
    const doc = document.documentElement;
    const nav = navigator as Navigator & {
      wakeLock?: { request: (type: "screen") => Promise<{ release: () => Promise<void> }> };
    };
    const apis: Parameters<typeof requestImmersive>[0] = {};
    if (typeof doc.requestFullscreen === "function" && document.fullscreenElement === null) {
      apis.requestFullscreen = () => doc.requestFullscreen();
    }
    if (nav.wakeLock !== undefined) apis.wakeLock = nav.wakeLock;
    const granted = await requestImmersive(apis);
    document.body.dataset.fullscreen = String(granted.fullscreen);
    document.body.dataset.wakeLock = String(granted.wakeLock);
    // Refused: the next touch tries again (a failed attempt must not end the tries).
    if (apis.requestFullscreen !== undefined && !granted.fullscreen) this.immersive = false;
  }

  private async requestWakeLock(): Promise<void> {
    // A wake lock is released when the page is hidden: take it again when it is back.
    try {
      await (
        navigator as Navigator & { wakeLock?: { request: (t: "screen") => Promise<unknown> } }
      ).wakeLock?.request("screen");
    } catch {
      // Refused: the screen may dim.
    }
  }

  /** Moves the drawn sticks to match the state. Cheap: called at the pilot rate. */
  render(): void {
    if (!this.enabled) return;
    for (const name of ["left", "right"] as const) {
      const zone = element(`touch-${name}`);
      const base = zone.firstElementChild as HTMLElement;
      const knob = base.firstElementChild as HTMLElement;
      const rect = zone.getBoundingClientRect();
      const centre = this.sticks.baseCentre(name) ?? {
        x: name === "left" ? rect.left + REST_INSET_PX : rect.right - REST_INSET_PX,
        y: rect.bottom - REST_INSET_PX,
      };
      const k = this.sticks.knob(name);
      base.style.transform = `translate(${Math.round(centre.x - rect.left)}px, ${Math.round(centre.y - rect.top)}px)`;
      knob.style.transform = `translate(${Math.round(k.x * STICK_RADIUS_PX)}px, ${Math.round(k.y * STICK_RADIUS_PX)}px)`;
      base.dataset.active = String(this.sticks.fingerOn(name) !== undefined);
    }
  }
}
