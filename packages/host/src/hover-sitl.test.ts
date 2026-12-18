// Headless closed-loop hover (#6, #27, #34): unmodified ArduPlane SITL flies the example long-body
// double-X tailsitter, compiled from examples/x-tail-tailsitter/aircraft.yaml (the motors at the
// tips of the tail X verify their numbering and spin directions here), on our physics, motors only,
// with aerodynamics from its quick aero bake and the prop wash over the tail X (#15), with a
// scripted pilot: arm, climb to 3 m, hover 10 s, check that each stick moves the aircraft the right
// way, land, disarm.
//
// Skipped unless SITL_HOVER=1. scripts/sitl-hover.sh starts SITL with the copter-tailsitter
// parameter file (docker/sitl/params/copter-tailsitter.parm, checked against the profile by
// hover-params.test.ts) and runs this file inside SITL's network namespace, in free-run.
import {
  ArduPilotJsonLink,
  COPTER_TAILSITTER,
  type FirmwareFrame,
  MavlinkStatusClient,
} from "@drone-sim/firmware-ardupilot";
import {
  RigidBodyPhysics,
  rotate,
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
import { type HoverPhase, HoverScript, type StickCheck } from "./pilot.js";

const DEG = 180 / Math.PI;

/** The nose (body +x), which points up in hover: its tilt shows where the thrust leans, NED. */
const noseNed = (t: TruthState) => rotate(t.attitudeNedFrd, [1, 0, 0]);

/**
 * Tilt of the aircraft from upright hover, degrees: the angle between the nose (body +x) and
 * straight up. A tailsitter hovers nose up, so 0 is level hover in its copter frame.
 */
function tiltDeg(t: TruthState): number {
  return Math.acos(Math.min(1, Math.max(-1, -noseNed(t)[2]))) * DEG;
}

/** Heading of the belly (the copter frame's front) in the horizontal plane, degrees from north. */
function headingDeg(t: TruthState): number {
  const belly = rotate(t.attitudeNedFrd, [0, 0, 1]);
  return Math.atan2(belly[1], belly[0]) * DEG;
}

/**
 * The example's aero bake (#15): scripts/sitl-hover.sh bakes it first (scripts/aero-bake.sh), so
 * it must be current. Without one the test fails instead of flying without aerodynamics.
 */
const BAKE = findExampleAeroBake();

/**
 * The compiled example aircraft (examples/x-tail-tailsitter), as SITL's parameter file assumes, with
 * aerodynamics (the baked tables and the prop wash over the tail X) when the bake is there.
 */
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
const fmt = (r: Range | undefined, digits = 2) =>
  r === undefined ? "n/a" : `${r.min.toFixed(digits)} .. ${r.max.toFixed(digits)}`;

/**
 * When to arm, s of simulation time. Plane-4.7.3 refuses to arm ("AHRS: not using configured AHRS
 * type") until EKF3 uses GPS, which SITL reached at 50 s of simulation time in every run so far.
 * Lockstep makes that time repeatable; 10 s margin on top.
 */
const ARM_AT_S = 60;
/** Hard limit on the flight, s of simulation time. */
const LIMIT_S = 150;

/**
 * After the hover: pitch forward, roll right, yaw right, each a short pulse and its mirror image.
 * The aircraft hovers with its belly to the north, so the copter frame's front is north and its
 * right is east (see bodyToCopterFrame in firmware-ardupilot). A wrong motor number, spin
 * direction or RC channel shows up as a move the wrong way or on the wrong axis.
 */
const CHECKS: readonly StickCheck[] = [
  { axis: "pitch", stick: -0.3, holdS: 0.5, settleS: 3 },
  { axis: "roll", stick: 0.3, holdS: 0.5, settleS: 3 },
  { axis: "yaw", stick: 0.3, holdS: 0.5, settleS: 3 },
];

/** Props turning: every motor command at least this (ArduPilot spins armed motors at 0.1). */
const SPINNING = 0.05;

/** What one stick check did. */
interface CheckResult {
  /** How far the nose leaned north and east during the first ("out") part, as components of the unit nose vector. */
  north: Range;
  east: Range;
  headingStartDeg: number;
  /**
   * Heading change from the start of the check, over the whole check, degrees. Yaw comes only
   * from the propellers' drag torque, so the turn lags the stick and is not over with "out".
   */
  turn: Range;
}

describe.skipIf(process.env.SITL_HOVER !== "1")("closed-loop hover on ArduPlane SITL", () => {
  test("example double-X tailsitter: arm, climb to 3 m, hover 10 s, stick checks, land, disarm", async () => {
    // Flown with aerodynamics enabled: the current quick bake and the prop wash over the tail X.
    expect(BAKE.status, "examples/x-tail-tailsitter/baked: run scripts/aero-bake.sh").toBe(
      "current",
    );
    expect(MODEL.aero?.washed.length).toBe(4);
    const model = MODEL;
    const link = await ArduPilotJsonLink.open({
      address: "127.0.0.1",
      outputMap: COPTER_TAILSITTER.outputs(model),
      timeoutMs: 5000,
    });
    const mav = await MavlinkStatusClient.connect("127.0.0.1", 5760);
    const physics = new RigidBodyPhysics(model);
    let truth: TruthState | undefined;
    const pilot = new HoverScript({
      heightM: () => (truth === undefined ? 0 : heightOf(truth)),
      armAtS: ARM_AT_S,
      propsSpinning: () => lastMotors.length > 0 && Math.min(...lastMotors) >= SPINNING,
      checks: CHECKS,
    });

    const perPhase: Partial<Record<HoverPhase, { height?: Range; tilt?: Range; heading?: Range }>> =
      {};
    const checks: CheckResult[] = [];
    let crash: string | undefined;
    let maxHeight = 0;
    let maxDrift = 0;
    let maxMotor = 0;
    let armedSeenAtS: number | undefined;
    let disarmedAfterFlightAtS: number | undefined;
    let liveOutputsAtS: number | undefined;
    /** First time the props spun while the arm switch was up, before the climb. */
    let propsSpunAtS: number | undefined;
    let lastMotors: number[] = [];
    /** The largest flap deflection the servos reached, degrees (#35). */
    let maxFlapDeg = 0;
    const phaseLog: string[] = [];
    /** Status texts with the simulation time they arrived at. */
    const texts: string[] = [];
    let lastPhase: HoverPhase = pilot.phase;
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
          if (liveOutputsAtS === undefined && f.raw.some((p) => p !== 0)) liveOutputsAtS = t.timeS;
          // The motors only: the flaps' commands (#35) are -1..1 around neutral.
          lastMotors = model.rotors.map((r) => f.actuators[r.actuatorId] ?? 0);
          for (const a of t.flapDeflectionsRad ?? []) {
            maxFlapDeg = Math.max(maxFlapDeg, (Math.abs(a) * 180) / Math.PI);
          }
          if (
            pilot.phase === "arm" &&
            propsSpunAtS === undefined &&
            Math.min(...lastMotors) >= SPINNING
          ) {
            propsSpunAtS = t.timeS;
          }
          if (pilot.phase !== lastPhase) {
            phaseLog.push(
              `${pilot.phase}@${t.timeS.toFixed(2)}s h=${heightOf(t).toFixed(2)} mav=${mav.status.mode}/${mav.status.armed ? "armed" : "disarmed"}`,
            );
            lastPhase = pilot.phase;
          }
          if (mav.status.armed && armedSeenAtS === undefined) armedSeenAtS = t.timeS;
          if (
            armedSeenAtS !== undefined &&
            !mav.status.armed &&
            disarmedAfterFlightAtS === undefined
          ) {
            disarmedAfterFlightAtS = t.timeS;
          }
          const s = perPhase[pilot.phase] ?? {};
          s.height = widen(s.height, heightOf(t));
          s.tilt = widen(s.tilt, tiltDeg(t));
          s.heading = widen(s.heading, headingDeg(t));
          perPhase[pilot.phase] = s;
          const c = pilot.check;
          if (pilot.phase === "checks" && c !== undefined) {
            const nose = noseNed(t);
            const r = checks[c.index];
            const start = r?.headingStartDeg ?? headingDeg(t);
            const out = c.part === "out";
            checks[c.index] = {
              north: out ? widen(r?.north, nose[0]) : (r?.north ?? { min: 0, max: 0 }),
              east: out ? widen(r?.east, nose[1]) : (r?.east ?? { min: 0, max: 0 }),
              headingStartDeg: start,
              turn: widen(r?.turn, headingDeg(t) - start),
            };
          }
          maxHeight = Math.max(maxHeight, heightOf(t));
          maxDrift = Math.max(maxDrift, Math.hypot(t.positionNed[0], t.positionNed[1]));
          maxMotor = Math.max(maxMotor, ...lastMotors);
          crash ??= crashReason(model, t);
          // Stop 5 s after the script disarmed: the firmware reports it in its 1 Hz heartbeat.
          const doneAt = pilot.phaseStartS.disarmed;
          return doneAt !== undefined && t.timeS > doneAt + 5;
        },
      });

      const wallS = (performance.now() - wallStart) / 1000;
      const summary = [
        `aero: ${BAKE.status} ${BAKE.status === "none" ? "" : `${BAKE.tables.level} bake ${BAKE.tables.solver}`}, washed wing area per rotor ${MODEL.aero?.washed.map((w) => `${(w.areaM2 * 1e4).toFixed(1)} cm²`).join(", ")}`,
        `sim ${result.truth.timeS.toFixed(1)} s in ${wallS.toFixed(1)} s wall (${(result.truth.timeS / wallS).toFixed(1)}x), ${result.frames} frames, ${result.resets} resets, stopped by ${result.stoppedBy}`,
        `outputs live at ${liveOutputsAtS?.toFixed(2)} s, props spinning at ${propsSpunAtS?.toFixed(2)} s after ${pilot.armAttempts} refused arm attempts, armed (MAVLink) at ${armedSeenAtS?.toFixed(2)} s, disarmed at ${disarmedAfterFlightAtS?.toFixed(2)} s`,
        `phases: ${phaseLog.join(" | ")}`,
        ...Object.entries(perPhase).map(
          ([p, s]) =>
            `${p}: height ${fmt(s.height)} m, tilt ${fmt(s.tilt, 1)} deg, heading ${fmt(s.heading, 1)} deg`,
        ),
        ...CHECKS.map((c, i) => {
          const r = checks[i];
          return `check ${c.axis} ${c.stick}: nose north ${fmt(r?.north, 3)}, east ${fmt(r?.east, 3)}, heading from ${r?.headingStartDeg.toFixed(1)} deg, turn ${fmt(r?.turn, 1)} deg`;
        }),
        `max height ${maxHeight.toFixed(2)} m, max horizontal drift ${maxDrift.toFixed(2)} m, max motor command ${maxMotor.toFixed(3)}, max flap deflection ${maxFlapDeg.toFixed(2)} deg`,
        `final mode ${mav.status.mode}, armed ${mav.status.armed}, crash ${crash ?? "none"}`,
        `status texts: ${texts.join(" / ")}`,
      ];
      console.info(`hover-sitl:\n  ${summary.join("\n  ")}`);

      // The script went through every phase and the firmware did what the switches asked.
      expect(pilot.phase).toBe("disarmed");
      // Armed on the switch: the props spun before the climb (the outputs, in lockstep), and the
      // firmware reported it (MAVLink heartbeats arrive asynchronously, so only that it did).
      expect(propsSpunAtS).toBeDefined();
      expect(propsSpunAtS as number).toBeLessThan(pilot.phaseStartS.climb as number);
      expect(armedSeenAtS).toBeDefined();
      // Disarmed on the switch: motors stopped, and the firmware reported it.
      expect(Math.max(...lastMotors)).toBe(0);
      expect(disarmedAfterFlightAtS).toBeDefined();
      expect(mav.status.armed).toBe(false);
      expect(mav.status.mode).toBe("QHOVER");
      expect(result.resets).toBe(0);

      // No crash, and back on the ground, upright, at the end.
      expect(crash).toBeUndefined();
      expect(heightOf(result.truth)).toBeLessThan(0.05);
      expect(tiltDeg(result.truth)).toBeLessThan(10);

      // Altitude: reached 3 m, held it within ±0.5 m for the 10 s hover and the stick checks,
      // never climbed away.
      const hover = perPhase.hover;
      expect(hover?.height?.min).toBeGreaterThan(2.5);
      expect(hover?.height?.max).toBeLessThan(3.5);
      expect(perPhase.checks?.height?.min).toBeGreaterThan(2.5);
      expect(perPhase.checks?.height?.max).toBeLessThan(3.5);
      expect(maxHeight).toBeLessThan(3.5);
      expect(
        (pilot.phaseStartS.checks as number) - (pilot.phaseStartS.hover as number),
      ).toBeGreaterThanOrEqual(10);

      // Attitude: upright within 10° whenever flying with centred sticks, within 5° while
      // hovering; the 0.3 stick pulses may lean it up to 15°.
      for (const p of ["climb", "hover", "descend"] as const) {
        expect(perPhase[p]?.tilt?.max, `tilt during ${p}`).toBeLessThan(10);
      }
      expect(hover?.tilt?.max).toBeLessThan(5);
      expect(perPhase.checks?.tilt?.max).toBeLessThan(15);
      // Heading held: the copter frame's yaw (the aircraft's roll axis) drifts by less than 10°.
      const heading = hover?.heading;
      expect((heading?.max ?? 0) - (heading?.min ?? 0)).toBeLessThan(10);

      // Stick checks: each stick moves the aircraft the right way, on its own axis.
      const [pitch, roll, yaw] = checks;
      const sin2deg = Math.sin(2 / DEG);
      // Pitch forward: the thrust leans north (the copter front), clearly more than east-west.
      expect(pitch?.north.max).toBeGreaterThan(sin2deg);
      expect(pitch?.north.max).toBeGreaterThan(
        3 * Math.max(Math.abs(pitch?.east.min ?? 1), Math.abs(pitch?.east.max ?? 1)),
      );
      // Roll right: the thrust leans east (the copter right).
      expect(roll?.east.max).toBeGreaterThan(sin2deg);
      expect(roll?.east.max).toBeGreaterThan(
        3 * Math.max(Math.abs(roll?.north.min ?? 1), Math.abs(roll?.north.max ?? 1)),
      );
      // Yaw right: clockwise seen from above, so the belly's heading increases (north → east),
      // clearly, and much more than it swings back with the opposite pulse.
      expect(yaw?.turn.max).toBeGreaterThan(5);
      expect(yaw?.turn.max).toBeGreaterThan(2 * Math.abs(yaw?.turn.min ?? 99));
      // Pitch and roll do not turn the aircraft; yaw does not lean it.
      for (const c of [pitch, roll]) {
        expect(Math.max(Math.abs(c?.turn.min ?? 99), Math.abs(c?.turn.max ?? 99))).toBeLessThan(3);
      }
      const lean = (r: Range | undefined) => Math.max(Math.abs(r?.min ?? 1), Math.abs(r?.max ?? 1));
      expect(Math.max(lean(yaw?.north), lean(yaw?.east))).toBeLessThan(sin2deg);
    } finally {
      mav.close();
      await link.close();
    }
  }, 600_000);
});
