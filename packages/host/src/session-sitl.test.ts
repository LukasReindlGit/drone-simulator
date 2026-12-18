// The session against unmodified ArduPlane SITL (#9): fly the example tailsitter up to a
// hover, then kill SITL from outside while it hovers. The session must end in
// failed(sitl_exited), with the physics frozen at the last good state and the flight log complete.
//
// Skipped unless SITL_SESSION=1. scripts/sitl-session.sh starts SITL with the copter-tailsitter
// parameter file and runs this file inside SITL's network namespace, in free-run. When this test
// writes the file named by SITL_KILL_MARKER, the script kills the SITL container (`docker kill`,
// SIGKILL). SITL is started by the script, not by the session, so its exit is seen the way a
// process outside our control is seen: the operating system closes the dead process's MAVLink TCP
// connection.
import { mkdtempSync, readFileSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import {
  ArduPilotJsonLink,
  COPTER_TAILSITTER,
  type FirmwareExit,
  type FirmwareInstance,
  formatParamFile,
  MavlinkStatusClient,
  type OutputMap,
  type ParamSet,
} from "@drone-sim/firmware-ardupilot";
import type { TruthState } from "@drone-sim/physics";
import { describe, expect, test } from "vitest";
import { compileBakedExample, tailsitterRestHeightM, tailsitterSpawn } from "./example-aircraft.js";
import { HoverScript } from "./pilot.js";
import { fileLogSink, type LogRecord } from "./recorder.js";
import { type FirmwareLauncher, Session, type SessionState } from "./session.js";

const PARAM_FILE = new URL("../../../docker/sitl/params/copter-tailsitter.parm", import.meta.url);

/**
 * The firmware the script started: the JSON link on 127.0.0.1:9002 and the MAVLink connection on
 * 127.0.0.1:5760 as the witness of the process. Checks that SITL runs with exactly the parameters
 * the session asks for.
 */
class ScriptStartedSitl implements FirmwareLauncher {
  async launch(params: ParamSet, outputs: OutputMap): Promise<FirmwareInstance> {
    expect(readFileSync(PARAM_FILE, "utf8").endsWith(formatParamFile(params))).toBe(true);
    const link = await ArduPilotJsonLink.open({
      address: "127.0.0.1",
      outputMap: outputs,
      timeoutMs: 5000,
    });
    const mav = await MavlinkStatusClient.connect("127.0.0.1", 5760);
    const exited = mav.closed.then(
      ({ byUs }): FirmwareExit => ({
        code: null,
        signal: null,
        detail: byUs ? "stopped by the session" : "SITL closed its MAVLink connection",
      }),
    );
    return {
      link,
      exited,
      async stop() {
        mav.close();
        await link.close();
      },
    };
  }
}

/** Props turning: every motor command at least this (ArduPilot spins armed motors at 0.1). */
const SPINNING = 0.05;
/** Kill SITL after this long in the hover, s of simulation time. */
const KILL_AFTER_HOVER_S = 2;
/** Give up (stop the session) if SITL was not killed by then, s of simulation time. */
const LIMIT_S = 150;

describe.skipIf(process.env.SITL_SESSION !== "1")("session on ArduPlane SITL", () => {
  test("SITL killed mid-flight: failed(sitl_exited), physics frozen, log complete", async () => {
    const marker = process.env.SITL_KILL_MARKER;
    if (marker === undefined) throw new Error("SITL_KILL_MARKER is not set");
    // With its aero bake (scripts/sitl-session.sh bakes first): the parameter file is written for it.
    const { model } = compileBakedExample();
    const rest = tailsitterRestHeightM(model);
    const heightOf = (t: TruthState) => -t.positionNed[2] - rest;
    let truth: TruthState | undefined;
    let motors: number[] = [];
    const pilot = new HoverScript({
      heightM: () => (truth === undefined ? 0 : heightOf(truth)),
      // Plane-4.7.3 arms once EKF3 uses GPS, at about 50 s (hover-sitl.test.ts).
      armAtS: 60,
      propsSpinning: () => motors.length > 0 && Math.min(...motors) >= SPINNING,
      hoverS: 1000,
    });
    const logPath = join(mkdtempSync(join(tmpdir(), "drone-sim-session-")), "flight.jsonl");
    const states: SessionState["kind"][] = [];
    let killRequestedAtS: number | undefined;
    let killHeightM = 0;
    let framesAtEnd = 0;
    const wallStart = performance.now();
    const session: Session = new Session({
      profile: COPTER_TAILSITTER,
      launcher: new ScriptStartedSitl(),
      pacing: "free-run",
      openLog: () => fileLogSink(logPath),
      onState: (s) => states.push(s.kind),
      onFrame: (t, f) => {
        truth = t;
        // The motors only: the flaps' commands (#35) are -1..1 around neutral.
        motors = model.rotors.map((r) => f.actuators[r.actuatorId] ?? 0);
        const hoverS = pilot.phaseStartS.hover;
        if (
          killRequestedAtS === undefined &&
          pilot.phase === "hover" &&
          hoverS !== undefined &&
          t.timeS >= hoverS + KILL_AFTER_HOVER_S
        ) {
          killRequestedAtS = t.timeS;
          killHeightM = heightOf(t);
          writeFileSync(marker, `${t.timeS}\n`);
        }
        if (t.timeS > LIMIT_S) session.stop();
      },
    });

    const end = await session.fly({ model, spawn: tailsitterSpawn(model), pilot });
    framesAtEnd = session.frames;
    const wallS = (performance.now() - wallStart) / 1000;
    const lastGood = end.kind === "failed" ? end.failure.lastGood : undefined;
    console.info(
      [
        "session-sitl:",
        `  end ${JSON.stringify(end.kind === "failed" ? { ...end.failure, lastGood: undefined } : end)}`,
        `  states ${states.join(" → ")}`,
        `  kill requested at ${killRequestedAtS?.toFixed(2)} s, height ${killHeightM.toFixed(2)} m`,
        `  last good state at ${lastGood?.timeS.toFixed(2)} s, height ${lastGood === undefined ? "n/a" : heightOf(lastGood).toFixed(2)} m`,
        `  ${framesAtEnd} frames, ${session.resets} resets, ${wallS.toFixed(1)} s wall, real-time factor ${session.realTimeFactor?.toFixed(1)}`,
      ].join("\n"),
    );

    // The kill came while hovering, and the session saw the process go.
    expect(killRequestedAtS).toBeDefined();
    expect(killHeightM).toBeGreaterThan(2.5);
    expect(states).toEqual(["starting", "waiting_for_firmware", "flying", "failed"]);
    expect(end).toMatchObject({
      kind: "failed",
      failure: {
        kind: "sitl_exited",
        exit: { detail: "SITL closed its MAVLink connection" },
      },
    });
    // Physics frozen at the last good state: still in the air (SITL died, the aircraft did not
    // fall), no frame after it.
    expect(lastGood).toBeDefined();
    expect(lastGood?.timeS).toBeGreaterThanOrEqual(killRequestedAtS as number);
    expect(heightOf(lastGood as TruthState)).toBeGreaterThan(2.5);
    expect(session.truth).toBe(lastGood);
    expect(session.frames).toBe(framesAtEnd);
    expect(session.resets).toBe(0);

    // The flight log: header with the parameter set, every frame, the states, the failure last.
    const records = readFileSync(logPath, "utf8")
      .trimEnd()
      .split("\n")
      .map((l) => JSON.parse(l) as LogRecord);
    expect(records[0]).toMatchObject({
      type: "header",
      params: Object.fromEntries(COPTER_TAILSITTER.params(model)),
    });
    expect(records.filter((r) => r.type === "frame")).toHaveLength(framesAtEnd);
    const last = records.at(-1);
    expect(last).toMatchObject({ type: "event", event: "state", state: "failed" });
    expect(last?.type === "event" ? last.failure : undefined).toMatchObject({
      kind: "sitl_exited",
    });
    const lastFrame = [...records].reverse().find((r) => r.type === "frame");
    expect(lastFrame?.type === "frame" ? lastFrame.truth : undefined).toEqual(
      JSON.parse(JSON.stringify(lastGood)),
    );
    // PWM in: the motors were live in the hover.
    expect(
      lastFrame?.type === "frame" ? Math.min(...lastFrame.raw.slice(4, 8)) : 0,
    ).toBeGreaterThan(1000);
  }, 600_000);
});
