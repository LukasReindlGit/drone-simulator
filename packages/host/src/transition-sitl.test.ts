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
  compileBakedExample,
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
const MODEL = (BAKE.status === "current" ? compileBakedExample() : compileExampleAircraft()).model;
const REST_HEIGHT_M = tailsitterRestHeightM(MODEL);
/** The parameter set SITL flies with (the profile's, checked against the file by hover-params.test.ts). */
const PARAMS = COPTER_TAILSITTER.params(MODEL);
/** The phases in the order the script flies them (`TransitionScript`). */
const PHASE_ORDER: readonly TransitionPhase[] = [
  "wait",
  "arm",
  "climb",
  "hover",
  "forward",
  "cruise",
  "level",
  "back",
  "rehover",
  "land",
  "landed",
  "disarmed",
];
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
/** After the tip-over: settle at the cruise airspeed, then the straight and level part (#36: ≥ 20 s). */
const CRUISE_S = 5;
const LEVEL_S = 20;

/**
 * The bands the test asserts. They say what "hover", "level flight" and "a safe transition" mean
 * here; they are pass criteria of the test, not parameters of the aircraft or the firmware.
 */
const PASS = {
  /** From the tip-over to the end of the hover after it, never below half the hover height, m. */
  safeHeightM: TARGET_HEIGHT_M / 2,
  /** Hover: the height within this of the target, m, the nose this close to straight up, deg. */
  hoverHeightM: 2,
  hoverTiltDeg: 5,
  /** Hover and landing: slower than this through the air, m/s. */
  hoverAirspeedMps: 3,
  /** Each transition done within this, s (the firmware times out at 1.5× its own estimate). */
  transitionS: 10,
  /** Level flight: the height within this band (max - min), m. */
  levelHeightBandM: 4,
  /** Level flight: pitch and angle of attack inside these, deg (stall is near 20° α). */
  levelPitchDeg: [-5, 15],
  levelAlphaDeg: [0, 15],
  /** Level flight: wings level within this, deg, and the heading held within this, deg. */
  levelBankDeg: 5,
  levelHeadingDeg: 5,
  /** Tip-over and settling: wings level within this, deg. */
  transitionBankDeg: 10,
  /** The hover after the transition back: the nose this close to straight up, deg. */
  rehoverTiltDeg: 25,
  /**
   * The tip back up turns speed into height (a zoom climb): from the level flight's highest point
   * to the highest point of the hover after it, at most this, m.
   */
  zoomClimbM: 30,
  /** The landing descends: never more than this above where the landing mode took over, m. */
  landingRiseM: 1,
} as const;

interface PhaseStats {
  height?: Range;
  tilt?: Range;
  pitch?: Range;
  bank?: Range;
  airspeed?: Range;
  alpha?: Range;
  heading?: Range;
  /** The heading at the phase's first sample, and how far it went from it, deg. */
  heading0?: number;
  headingChange?: number;
  /** The phase's first and last samples. */
  first?: { height: number };
  last?: { height: number; tilt: number; airspeed: number };
}

/** a - b wrapped to -180..180 degrees. */
const angleDiff = (a: number, b: number) => ((((a - b) % 360) + 540) % 360) - 180;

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
      levelS: LEVEL_S,
      forwardTimeoutS: PASS.transitionS,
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
            s.heading0 ??= noseHeadingDeg(t);
            s.first ??= { height: heightOf(t) };
            s.last = { height: heightOf(t), tilt: tiltDeg(t), airspeed: airspeedOf(t) };
            s.headingChange = Math.max(
              s.headingChange ?? 0,
              Math.abs(angleDiff(noseHeadingDeg(t), s.heading0)),
            );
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
      /** How long a phase lasted, s: to the start of the next one (NaN if it did not end). */
      const phaseSeconds = (p: TransitionPhase): number => {
        const i = PHASE_ORDER.indexOf(p);
        const start = pilot.phaseStartS[p];
        const end = pilot.phaseStartS[PHASE_ORDER[i + 1] ?? p];
        return start === undefined || end === undefined ? Number.NaN : end - start;
      };
      const phaseDuration = (p: TransitionPhase) =>
        `${pilot.phaseStartS[p]?.toFixed(1)} s, ${phaseSeconds(p).toFixed(1)} s long`;
      const summary = [
        `aero: ${BAKE.status} ${BAKE.status === "none" ? "" : `${BAKE.tables.level} bake ${BAKE.tables.solver}`}`,
        `sim ${result.truth.timeS.toFixed(1)} s in ${wallS.toFixed(1)} s wall, ${result.frames} frames, ${result.resets} resets, stopped by ${result.stoppedBy}`,
        `armed (MAVLink) at ${armedSeenAtS?.toFixed(2)} s, disarmed at ${disarmedAfterFlightAtS?.toFixed(2)} s, ${pilot.armAttempts} refused arm attempts, forward timed out ${pilot.forwardTimedOut}`,
        `phases: ${phaseLog.join(" | ")}`,
        ...Object.entries(perPhase).map(
          ([p, s]) =>
            `${p} (${phaseDuration(p as TransitionPhase)}): height ${fmt(s.height)} m, airspeed ${fmt(s.airspeed)} m/s, pitch ${fmt(s.pitch)} deg, bank ${fmt(s.bank)} deg, alpha ${fmt(s.alpha)} deg, heading ${fmt(s.heading, 0)} deg (held within ${s.headingChange?.toFixed(1)} deg)`,
        ),
        `parameters: ${["AIRSPEED_MIN", "AIRSPEED_CRUISE", "AIRSPEED_MAX", "TRIM_THROTTLE"].map((n) => `${n} ${PARAMS.get(n)}`).join(", ")}`,
        `motor command ${minMotor.toFixed(3)} .. ${maxMotor.toFixed(3)}, max flap deflection ${maxFlapDeg.toFixed(1)} deg`,
        `final mode ${mav.status.mode}, armed ${mav.status.armed}, crash ${crash ?? "none"}`,
        `status texts: ${texts.join(" / ")}`,
      ];
      console.info(`transition-sitl:\n  ${summary.join("\n  ")}`);
      console.info(`transition-sitl flight log (every 0.5 s):\n${flightLog.join("\n")}`);

      // The whole flight: no crash, every phase flown, disarmed on the ground at the end.
      expect(crash).toBeUndefined();
      expect(pilot.forwardTimedOut).toBe(false);
      expect(pilot.phase).toBe("disarmed");
      expect(disarmedAfterFlightAtS, "the firmware disarmed after the landing").toBeDefined();
      const stats = (p: TransitionPhase) => {
        const s = perPhase[p];
        if (s === undefined) throw new Error(`phase ${p} was not flown`);
        return s as Required<PhaseStats>;
      };

      // Climb and hover: upright, slow, then holding the target height.
      expect(stats("climb").tilt.max).toBeLessThanOrEqual(PASS.hoverTiltDeg);
      expect(stats("climb").airspeed.max).toBeLessThanOrEqual(PASS.hoverAirspeedMps);
      const hover = stats("hover");
      expect(hover.height.min).toBeGreaterThanOrEqual(TARGET_HEIGHT_M - PASS.hoverHeightM);
      expect(hover.height.max).toBeLessThanOrEqual(TARGET_HEIGHT_M + PASS.hoverHeightM);
      expect(hover.tilt.max).toBeLessThanOrEqual(PASS.hoverTiltDeg);
      expect(hover.airspeed.max).toBeLessThanOrEqual(PASS.hoverAirspeedMps);

      // Tip-over and settling at the cruise airspeed: quick, wings level, at a safe height.
      expect(phaseSeconds("forward")).toBeLessThanOrEqual(PASS.transitionS);
      for (const p of ["forward", "cruise"] as const) {
        expect(stats(p).height.min, p).toBeGreaterThanOrEqual(PASS.safeHeightM);
        expect(Math.abs(stats(p).bank.min), p).toBeLessThanOrEqual(PASS.transitionBankDeg);
        expect(Math.abs(stats(p).bank.max), p).toBeLessThanOrEqual(PASS.transitionBankDeg);
      }

      // Straight and level for LEVEL_S: height, airspeed between the firmware's limits, attitude.
      const level = stats("level");
      expect(phaseSeconds("level")).toBeGreaterThanOrEqual(LEVEL_S);
      expect(level.height.min).toBeGreaterThanOrEqual(PASS.safeHeightM);
      expect(level.height.max - level.height.min).toBeLessThanOrEqual(PASS.levelHeightBandM);
      expect(level.airspeed.min).toBeGreaterThanOrEqual(PARAMS.get("AIRSPEED_MIN") ?? Number.NaN);
      expect(level.airspeed.max).toBeLessThanOrEqual(PARAMS.get("AIRSPEED_MAX") ?? Number.NaN);
      expect(level.pitch.min).toBeGreaterThanOrEqual(PASS.levelPitchDeg[0]);
      expect(level.pitch.max).toBeLessThanOrEqual(PASS.levelPitchDeg[1]);
      expect(level.alpha.min).toBeGreaterThanOrEqual(PASS.levelAlphaDeg[0]);
      expect(level.alpha.max).toBeLessThanOrEqual(PASS.levelAlphaDeg[1]);
      expect(Math.abs(level.bank.min)).toBeLessThanOrEqual(PASS.levelBankDeg);
      expect(Math.abs(level.bank.max)).toBeLessThanOrEqual(PASS.levelBankDeg);
      expect(level.headingChange).toBeLessThanOrEqual(PASS.levelHeadingDeg);

      // Tip back up and hover again: quick, between a safe height and the zoom climb's top,
      // wings level, upright, and hovering (slow and upright) by the end of the hover.
      expect(phaseSeconds("back")).toBeLessThanOrEqual(PASS.transitionS);
      const zoomTopM = level.height.max + PASS.zoomClimbM;
      const back = stats("back");
      expect(back.height.min).toBeGreaterThanOrEqual(PASS.safeHeightM);
      expect(back.height.max).toBeLessThanOrEqual(zoomTopM);
      expect(Math.abs(back.bank.min)).toBeLessThanOrEqual(PASS.transitionBankDeg);
      expect(Math.abs(back.bank.max)).toBeLessThanOrEqual(PASS.transitionBankDeg);
      const rehover = stats("rehover");
      expect(rehover.height.min).toBeGreaterThanOrEqual(PASS.safeHeightM);
      expect(rehover.height.max).toBeLessThanOrEqual(zoomTopM);
      expect(rehover.tilt.max).toBeLessThanOrEqual(PASS.rehoverTiltDeg);
      expect(rehover.last.airspeed).toBeLessThanOrEqual(PASS.hoverAirspeedMps);
      expect(rehover.last.tilt).toBeLessThanOrEqual(PASS.hoverTiltDeg);

      // Landing: from where it hovered down to the ground, upright and slow all the way, and
      // standing upright once landed.
      const land = stats("land");
      expect(land.height.max).toBeLessThanOrEqual(land.first.height + PASS.landingRiseM);
      expect(land.last.height).toBeLessThanOrEqual(0.05);
      expect(land.tilt.max).toBeLessThanOrEqual(PASS.rehoverTiltDeg);
      expect(land.airspeed.max).toBeLessThanOrEqual(PASS.hoverAirspeedMps);
      expect(stats("landed").tilt.max).toBeLessThanOrEqual(PASS.hoverTiltDeg);
    } finally {
      mav.close();
      await link.close();
    }
  }, 900_000);
});
