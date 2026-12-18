// The flight view's cameras (#22), as plain numbers in the render world (x = East, y = Up,
// z = South: `coords.ts`), so they can be tested without a renderer. One key cycles the views.
import type { V3 } from "./coords.js";

export type CameraView = "chase" | "side" | "pilot" | "top";
export const CAMERA_VIEWS: readonly CameraView[] = ["chase", "side", "pilot", "top"];
export const VIEW_LABEL: Readonly<Record<CameraView, string>> = {
  chase: "Chase",
  side: "Side view",
  pilot: "Pilot on the ground",
  top: "From above",
};

/** Where an RC pilot stands: 10 m south of the pad, eyes 1.7 m above the ground. */
export const PILOT_EYE: V3 = [0, 1.7, 10];
/** Chase camera: extra distance behind per m/s of speed, m (named choice, see `cameraGoal`). */
export const CHASE_SECONDS_BEHIND = 0.15;
/** Chase camera lag at rest, s, and its floor at speed (named choices: the lag times the speed is the distance the aircraft gets ahead). */
export const CHASE_TAU_S = 0.35;
export const CHASE_TAU_MIN_S = 0.1;

/** The chase camera's follow time constant at `speedMps`: shorter as the aircraft gets faster, never below `CHASE_TAU_MIN_S`. */
export function chaseTauS(speedMps: number): number {
  return Math.max(CHASE_TAU_MIN_S, CHASE_TAU_S - 0.01 * Math.max(0, speedMps));
}

/** The camera never goes lower than this above the ground, m. */
export const MIN_CAMERA_HEIGHT_M = 0.3;

export interface CameraPose {
  position: [number, number, number];
  target: [number, number, number];
}

/** The view after `view` in `CAMERA_VIEWS`, wrapping round. */
export function nextView(view: CameraView): CameraView {
  const i = CAMERA_VIEWS.indexOf(view);
  return CAMERA_VIEWS[(i + 1) % CAMERA_VIEWS.length] as CameraView;
}

/**
 * Where the camera wants to be for the aircraft at `aircraft` (render world, m), facing
 * `headingNe` (unit [north, east], `flight-data.ts`), with `sizeM` its radius.
 * - chase: close behind and a little above, looking a little over it, so the way ahead shows.
 * - side: level with it, off its right side, looking straight at it: the whole body and both
 *   X shapes show, also when it stands on its tail.
 * - pilot: at `PILOT_EYE`, looking at it.
 * - top: high above, north up, looking down at it.
 */
export function cameraGoal(
  view: CameraView,
  aircraft: V3,
  headingNe: readonly [number, number],
  sizeM: number,
  speedMps = 0,
): CameraPose {
  const [ax, ay, az] = aircraft;
  switch (view) {
    case "chase": {
      // Close enough that the aircraft fills a clear part of the frame (about a third of the
      // height at a 55° field of view) while the pad and the next ring stay in view ahead.
      // Faster, further back (named choice: 0.15 s of flight more), so a plane at 25 m/s is not
      // a dot ahead of a camera that lags its goal.
      const distance = Math.max(1.1, sizeM * 4.5) + CHASE_SECONDS_BEHIND * speedMps;
      // North is -z, east is +x in the render world.
      const fx = headingNe[1];
      const fz = -headingNe[0];
      const y = Math.max(MIN_CAMERA_HEIGHT_M, ay + distance * 0.25);
      return {
        position: [ax - fx * distance, y, az - fz * distance],
        target: [ax + fx * sizeM * 2, ay + sizeM * 0.5, az + fz * sizeM * 2],
      };
    }
    case "side": {
      const distance = Math.max(1.4, sizeM * 5);
      // The right of the heading in the render world (north −z, east +x).
      // Forward is (east, −north) = (h1, −h0); right is forward turned 90° clockwise seen from
      // above: (h0, h1).
      const rx = headingNe[0];
      const rz = headingNe[1];
      return {
        position: [ax + rx * distance, Math.max(MIN_CAMERA_HEIGHT_M, ay), az + rz * distance],
        target: [ax, ay, az],
      };
    }
    case "pilot":
      return { position: [...PILOT_EYE], target: [ax, ay, az] };
    case "top":
      return { position: [ax, ay + 25, az + 6], target: [ax, ay, az] };
  }
}

/**
 * Moves `current` towards `goal` like a first-order lag with time constant `tauS`: the fraction
 * 1 − e^(−dt/τ) of the way, which is the same whatever the frame rate.
 */
export function follow(current: V3, goal: V3, dtS: number, tauS: number): [number, number, number] {
  const k = tauS <= 0 ? 1 : 1 - Math.exp(-Math.max(0, dtS) / tauS);
  return [
    current[0] + (goal[0] - current[0]) * k,
    current[1] + (goal[1] - current[1]) * k,
    current[2] + (goal[2] - current[2]) * k,
  ];
}
