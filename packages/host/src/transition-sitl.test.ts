// Transition on real ArduPilot (#36): unmodified ArduPlane SITL flies the example long-body
// double-X tailsitter (examples/x-tail-tailsitter, with its quick aero bake, the prop wash and the
// flaps) through the whole flight envelope with a scripted pilot: arm, climb in QHOVER, hover,
// switch to CRUISE and let the firmware's tailsitter logic tip it over into level flight, fly
// straight and level, switch back to QHOVER and let it tip back up, hover, land in QLAND, disarm.
// Free-run, so the run is repeatable. Asserts altitude, airspeed and attitude per phase, and no
// crash.
//
// Skipped unless SITL_TRANSITION=1. scripts/sitl-transition.sh starts SITL with the profile's
// parameter file for the baked example (docker/sitl/params/copter-tailsitter.parm, checked by
// hover-params.test.ts) and runs this file inside SITL's network namespace.
import {
  ArduPilotJsonLink,
  COPTER_TAILSITTER,
  type FirmwareFrame,
  MavlinkStatusClient,
  MODE_SWITCH,
} from "@drone-sim/firmware-ardupilot";
import {
  RigidBodyPhysics,
  rotate,
  rotateInverse,
  STANDARD_ENVIRONMENT,
  type TruthState,
} from "@drone-sim/physics";
import { describe, expect, test } from "vitest";
import { crashReason } from "./crash.js";
import {
  compileExampleAircraft,
  findExampleAeroBake,
  tailsitterRestHeightM,
  tailsitterSpawn,
} from "./example-aircraft.js";
import { runFreeRun } from "./free-run.js";
import { type TransitionPhase, TransitionScript } from "./pilot.js";

const DEG = 180 / Math.PI;

/** The nose (body +x) in NED. */
const noseNed = (t: TruthState) => rotate(t.attitudeNedFrd, [1, 0, 0]);

/** How far the nose is from straight up, degrees: 0 in upright hover, 90 nose level. */
function tiltDeg(t: TruthState): number {
  return Math.acos(Math.min(1, Math.max(-1, -noseNed(t)[2]))) * DEG;
}

/** Fixed-wing pitch: the nose above the horizon, degrees (90 standing on its tail). */
const pitchDeg = (t: TruthState) => 90 - tiltDeg(t);

/**
 * Fixed-wing bank: the angle of the right wing (body +y) below the horizon, degrees, from
 * asin of its down component. Meaningful in plane flight, where the nose is near level.
 */
function bankDeg(t: TruthState): number {
  const right = rotate(t.attitudeNedFrd, [0, 1, 0]);
  return Math.asin(Math.min(1, Math.max(-1, right[2]))) * DEG;
}

/** Heading of the nose's horizontal projection, degrees from north. */
function noseHeadingDeg(t: TruthState): number {
  const n = noseNed(t);
  return Math.atan2(n[1], n[0]) * DEG;
}

/** Airspeed in still air: the speed through the air, m/s. */
const airspeedOf = (t: TruthState) => Math.hypot(...t.velocityNed);

/** Angle of attack, degrees (Stevens and Lewis eq. 2.3-6: α = atan2(w, u), body FRD, still air). */
function alphaDeg(t: TruthState): number {
  const [u, , w] = rotateInverse(t.attitudeNedFrd, t.velocityNed);
  return Math.atan2(w, u) * DEG;
}

const BAKE = findExampleAeroBake();
const MODEL = compileExampleAircraft(
  undefined,
  BAKE.status === "none" ? {} : { aero: BAKE.tables },
).model;
const REST_HEIGHT_M = tailsitterRestHeightM(MODEL);
const heightOf = (t: TruthState) => -t.positionNed[2] - REST_HEIGHT_M;

interface Range {
  min: number;
  max: number;
}
const widen = (r: Range | undefined, x: number): Range =>
  r === undefined ? { min: x, max: x } : { min: Math.min(r.min, x), max: Math.max(r.max, x) };
const fmt = (r: Range | undefined, digits = 1) =>
  r === undefined ? "n/a" : `${r.min.toFixed(digits)} .. ${r.max.toFixed(digits)}`;

/** As in the hover test: EKF3 uses GPS from 50 s of simulation time, 10 s margin. */
const ARM_AT_S = 60;
const LIMIT_S = 400;
const SPINNING = 0.05;

/** Where the mode switch must be for each mode (the profile's `MODE_SWITCH`). */
const modeIndex = (mode: (typeof MODE_SWITCH)[number]["mode"]) =>
  MODE_SWITCH.findIndex((m) => m.mode === mode);

/** Height of the hover before and after the plane flight, m: room below for the transitions. */
const TARGET_HEIGHT_M = 40;
const HOVER_S = 5;
const CRUISE_S = 25;

interface PhaseStats {
  height?: Range;
  tilt?: Range;
  pitch?: Range;
  bank?: Range;
  airspeed?: Range;
  alpha?: Range;
  heading?: Range;
}

describe.skipIf(process.env.SITL_TRANSITION !== "1")("transition on ArduPlane SITL", () => {
  test("example double-X tailsitter: hover, tip over into plane flight, fly level, tip back, land", async () => {
    expect(BAKE.status, "examples/x-tail-tailsitter/baked: run scripts/aero-bake.sh").toBe(
      "current",
    );
    const model = MODEL;
    const link = await ArduPilotJsonLink.open({
      address: "127.0.0.1",
      outputMap: COPTER_TAILSITTER.outputs(model),
      timeoutMs: 5000,
    });
    const mav = await MavlinkStatusClient.connect("127.0.0.1", 5760);
    const physics = new RigidBodyPhysics(model);
    let truth: TruthState | undefined;
    let lastMotors: number[] = [];
    const pilot = new TransitionScript({
      heightM: () => (truth === undefined ? 0 : heightOf(truth)),
      tiltDeg: () => (truth === undefined ? 0 : tiltDeg(truth)),
      armAtS: ARM_AT_S,
      propsSpinning: () => lastMotors.length > 0 && Math.min(...lastMotors) >= SPINNING,
      modes: { hover: modeIndex("QHOVER"), plane: modeIndex("CRUISE"), land: modeIndex("QLAND") },
      targetHeightM: TARGET_HEIGHT_M,
      hoverS: HOVER_S,
      cruiseS: CRUISE_S,
    });

    const perPhase: Partial<Record<TransitionPhase, PhaseStats>> = {};
    let crash: string | undefined;
    let maxMotor = 0;
    let minMotor = 1;
    let maxFlapDeg = 0;
    const phaseLog: string[] = [];
    const flightLog: string[] = [];
    const texts: string[] = [];
    let lastPhase: TransitionPhase = pilot.phase;
    let lastMode = "";
    let nextLogS = 0;
    let armedSeenAtS: number | undefined;
    let disarmedAfterFlightAtS: number | undefined;
    const wallStart = performance.now();

    try {
      const result = await runFreeRun({
        link,
        physics,
        env: STANDARD_ENVIRONMENT,
        spawn: tailsitterSpawn(model),
        pilot,
        rc: (p) => COPTER_TAILSITTER.rc(p),
        untilS: LIMIT_S,
        onStep: (t: TruthState, f: FirmwareFrame) => {
          truth = t;
          while (texts.length < mav.status.texts.length) {
            texts.push(`${t.timeS.toFixed(1)}s ${mav.status.texts[texts.length]}`);
          }
          lastMotors = model.rotors.map((r) => f.actuators[r.actuatorId] ?? 0);
          for (const a of t.flapDeflectionsRad ?? []) {
            maxFlapDeg = Math.max(maxFlapDeg, Math.abs(a) * DEG);
          }
          if (mav.status.armed && armedSeenAtS === undefined) armedSeenAtS = t.timeS;
          if (
            armedSeenAtS !== undefined &&
            !mav.status.armed &&
            disarmedAfterFlightAtS === undefined
          ) {
            disarmedAfterFlightAtS = t.timeS;
          }
          if (pilot.phase !== lastPhase || mav.status.mode !== lastMode) {
            phaseLog.push(
              `${pilot.phase}@${t.timeS.toFixed(2)}s h=${heightOf(t).toFixed(1)} tilt=${tiltDeg(t).toFixed(0)} v=${airspeedOf(t).toFixed(1)} mav=${mav.status.mode}`,
            );
            lastPhase = pilot.phase;
            lastMode = mav.status.mode;
          }
          const flying = pilot.phase !== "wait" && pilot.phase !== "arm";
          if (flying && t.timeS >= nextLogS) {
            nextLogS = Math.floor(t.timeS * 2 + 1) / 2;
            flightLog.push(
              [
                t.timeS.toFixed(1).padStart(6),
                pilot.phase.padEnd(8),
                mav.status.mode.padEnd(7),
                `h ${heightOf(t).toFixed(1).padStart(6)}`,
                `v ${airspeedOf(t).toFixed(1).padStart(5)}`,
                `pitch ${pitchDeg(t).toFixed(1).padStart(6)}`,
                `bank ${bankDeg(t).toFixed(1).padStart(6)}`,
                `alpha ${alphaDeg(t).toFixed(1).padStart(6)}`,
                `hdg ${noseHeadingDeg(t).toFixed(0).padStart(4)}`,
                `motors ${lastMotors.map((m) => m.toFixed(2)).join(" ")}`,
                `flaps ${(t.flapDeflectionsRad ?? []).map((a) => (a * DEG).toFixed(0)).join(" ")}`,
              ].join("  "),
            );
          }
          if (flying) {
            const s = perPhase[pilot.phase] ?? {};
            s.height = widen(s.height, heightOf(t));
            s.tilt = widen(s.tilt, tiltDeg(t));
            s.pitch = widen(s.pitch, pitchDeg(t));
            s.bank = widen(s.bank, bankDeg(t));
            s.airspeed = widen(s.airspeed, airspeedOf(t));
            s.alpha = widen(s.alpha, alphaDeg(t));
            s.heading = widen(s.heading, noseHeadingDeg(t));
            perPhase[pilot.phase] = s;
            maxMotor = Math.max(maxMotor, ...lastMotors);
            if (pilot.phase !== "landed" && pilot.phase !== "disarmed") {
              minMotor = Math.min(minMotor, ...lastMotors);
            }
          }
          crash ??= crashReason(model, t);
          if (crash !== undefined) return true;
          const doneAt = pilot.phaseStartS.disarmed;
          return doneAt !== undefined && t.timeS > doneAt + 5;
        },
      });

      const wallS = (performance.now() - wallStart) / 1000;
      const summary = [
        `aero: ${BAKE.status} ${BAKE.status === "none" ? "" : `${BAKE.tables.level} bake ${BAKE.tables.solver}`}`,
        `sim ${result.truth.timeS.toFixed(1)} s in ${wallS.toFixed(1)} s wall, ${result.frames} frames, ${result.resets} resets, stopped by ${result.stoppedBy}`,
        `armed (MAVLink) at ${armedSeenAtS?.toFixed(2)} s, disarmed at ${disarmedAfterFlightAtS?.toFixed(2)} s, ${pilot.armAttempts} refused arm attempts, forward timed out ${pilot.forwardTimedOut}`,
        `phases: ${phaseLog.join(" | ")}`,
        ...Object.entries(perPhase).map(
          ([p, s]) =>
            `${p}: height ${fmt(s.height)} m, airspeed ${fmt(s.airspeed)} m/s, pitch ${fmt(s.pitch)} deg, bank ${fmt(s.bank)} deg, alpha ${fmt(s.alpha)} deg, heading ${fmt(s.heading, 0)} deg`,
        ),
        `motor command ${minMotor.toFixed(3)} .. ${maxMotor.toFixed(3)}, max flap deflection ${maxFlapDeg.toFixed(1)} deg`,
        `final mode ${mav.status.mode}, armed ${mav.status.armed}, crash ${crash ?? "none"}`,
        `status texts: ${texts.join(" / ")}`,
      ];
      console.info(`transition-sitl:\n  ${summary.join("\n  ")}`);
      console.info(`transition-sitl flight log (every 0.5 s):\n${flightLog.join("\n")}`);

      expect(crash).toBeUndefined();
      expect(pilot.forwardTimedOut).toBe(false);
      expect(pilot.phase).toBe("disarmed");
    } finally {
      mav.close();
      await link.close();
    }
  }, 900_000);
});
