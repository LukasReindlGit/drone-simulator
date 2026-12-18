// The flight view's cameras (#22), as plain numbers in the render world (x = East, y = Up,
// z = South: `coords.ts`), so they can be tested without a renderer. One key cycles the views.
import type { V3 } from "./coords.js";

export type CameraView = "chase" | "pilot" | "top";
export const CAMERA_VIEWS: readonly CameraView[] = ["chase", "pilot", "top"];
export const VIEW_LABEL: Readonly<Record<CameraView, string>> = {
  chase: "Chase",
  pilot: "Pilot on the ground",
  top: "From above",
};

/** Where an RC pilot stands: 10 m south of the pad, eyes 1.7 m above the ground. */
export const PILOT_EYE: V3 = [0, 1.7, 10];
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
 * - chase: behind and a little above, looking a little over it, so the way ahead shows.
 * - pilot: at `PILOT_EYE`, looking at it.
 * - top: high above, north up, looking down at it.
 */
export function cameraGoal(
  view: CameraView,
  aircraft: V3,
  headingNe: readonly [number, number],
  sizeM: number,
): CameraPose {
  const [ax, ay, az] = aircraft;
  switch (view) {
    case "chase": {
      const distance = Math.max(2.5, sizeM * 7);
      // North is -z, east is +x in the render world.
      const fx = headingNe[1];
      const fz = -headingNe[0];
      const y = Math.max(MIN_CAMERA_HEIGHT_M, ay + distance * 0.35);
      return {
        position: [ax - fx * distance, y, az - fz * distance],
        target: [ax + fx * sizeM * 2, ay + sizeM * 0.5, az + fz * sizeM * 2],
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
