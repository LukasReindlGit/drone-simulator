// Pacing of the flight loop (docs/07-architecture.md section 4, "Pacing"). The physics owns
// simulation time and the firmware follows it in lockstep; pacing only decides whether the loop
// waits for the wall clock between frames.
// - real-time: sleep until the wall clock has caught up with simulation time.
// - free-run: never sleep. For tests and batch evaluation.

export type PacingMode = "real-time" | "free-run";

/** The wall clock, injectable so that pacing can be tested without waiting. */
export interface Clock {
  /** Milliseconds from an arbitrary, fixed origin; never goes back. */
  nowMs(): number;
  sleep(ms: number): Promise<void>;
}

export const SYSTEM_CLOCK: Clock = {
  nowMs: () => performance.now(),
  sleep: (ms) => new Promise((resolve) => setTimeout(resolve, ms)),
};

/**
 * Shorter waits are skipped: Node's timers have a resolution of 1 ms, and the loop runs at most
 * this far ahead of the wall clock. Because the target time is absolute (anchor + simulation time),
 * a skipped or rounded-up wait is made good on a later frame, so the mean rate stays exact.
 */
export const MIN_SLEEP_MS = 1;

/**
 * When the loop falls behind the wall clock by more than this (a GC pause, an overloaded host), it
 * does not race to catch up: the anchor moves, and the flight continues at real time from there.
 * An overrun slows the simulation; it never makes it run faster than real time afterwards.
 */
export const MAX_LAG_MS = 100;

/** How often the real-time factor is measured, wall-clock ms. */
export const RTF_WINDOW_MS = 1000;

export class Pacer {
  private anchorWallMs = 0;
  private anchorSimS = 0;
  private windowWallMs = 0;
  private windowSimS = 0;
  /** Simulation seconds per wall-clock second over the last full window; undefined before one. */
  realTimeFactor: number | undefined;

  constructor(
    private pacingMode: PacingMode,
    private readonly clock: Clock = SYSTEM_CLOCK,
  ) {}

  get mode(): PacingMode {
    return this.pacingMode;
  }

  /**
   * Switches the mode mid-flight. Going to real-time re-anchors the timeline at `simTimeS`, so the
   * loop does not try to "catch up" with the simulation time that free-run raced through (#22:
   * the firmware's start-up runs in free-run, the flight in real time).
   */
  setMode(mode: PacingMode, simTimeS: number): void {
    if (mode === this.pacingMode) return;
    this.pacingMode = mode;
    if (mode === "real-time") {
      this.anchorWallMs = this.clock.nowMs();
      this.anchorSimS = simTimeS;
    }
  }

  /** Starts (or restarts, after a physics reset) the timeline: `simTimeS` happens now. */
  anchor(simTimeS: number): void {
    const now = this.clock.nowMs();
    this.anchorWallMs = now;
    this.anchorSimS = simTimeS;
    this.windowWallMs = now;
    this.windowSimS = simTimeS;
  }

  /** Called after each frame with the new simulation time. In real-time mode, waits as needed. */
  async pace(simTimeS: number): Promise<void> {
    if (this.mode === "real-time") {
      const due = this.anchorWallMs + (simTimeS - this.anchorSimS) * 1000;
      const ahead = due - this.clock.nowMs();
      if (ahead >= MIN_SLEEP_MS) await this.clock.sleep(ahead);
      else if (ahead < -MAX_LAG_MS) {
        this.anchorWallMs = this.clock.nowMs();
        this.anchorSimS = simTimeS;
      }
    }
    const now = this.clock.nowMs();
    const wall = now - this.windowWallMs;
    if (wall >= RTF_WINDOW_MS) {
      this.realTimeFactor = (simTimeS - this.windowSimS) / (wall / 1000);
      this.windowWallMs = now;
      this.windowSimS = simTimeS;
    }
  }
}
