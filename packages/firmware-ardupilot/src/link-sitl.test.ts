// ArduPilotJsonLink against the real, unmodified ArduPlane SITL container (docker/sitl).
//
// Skipped unless SITL_SMOKE=1. scripts/sitl-smoke.sh starts SITL with --model JSON:127.0.0.1 and
// runs this file inside SITL's network namespace, after sitl-smoke.test.ts.
import { describe, expect, test } from "vitest";
import { ArduPilotJsonLink } from "./ardupilot-link.js";
import type { FirmwareFrame, LinkEvent } from "./link.js";
import { type OutputMap, pwmToActuators } from "./outputs.js";
import { FDM_PORT } from "./servo-packet.js";
import { restSensors } from "./test-helpers.js";
import { type DatagramTransport, openUdpTransport } from "./transport.js";

/**
 * ArduPlane's default outputs as seen in the recorded packets: SERVO1, 2, 4 control surfaces
 * (SERVOn_MIN/TRIM/MAX defaults 1100/1500/1900), SERVO3 throttle, SERVO5..8 QuadPlane motors
 * (Q_M_PWM_MIN/MAX 1000/2000). Only here to exercise the mapping; the real map is the profile's.
 */
const MAP: OutputMap = [
  {
    channel: 1,
    actuator: "aileron",
    kind: "servo",
    pwmMinUs: 1100,
    pwmTrimUs: 1500,
    pwmMaxUs: 1900,
  },
  { channel: 3, actuator: "throttle", kind: "motor", pwmMinUs: 1100, pwmMaxUs: 1900 },
  { channel: 5, actuator: "motor1", kind: "motor", pwmMinUs: 1000, pwmMaxUs: 2000 },
  { channel: 8, actuator: "motor4", kind: "motor", pwmMinUs: 1000, pwmMaxUs: 2000 },
];
/** Sticks centred, throttle low: a plausible receiver. */
const RC = [1500, 1500, 1000, 1500];

/** Wraps a transport so the test can lose one reply on the way to SITL. */
function lossy(inner: DatagramTransport) {
  const ctl = { dropNext: false, dropped: 0 };
  const transport: DatagramTransport = {
    onMessage: (h) => inner.onMessage(h),
    onError: (h) => inner.onError(h),
    send(data, address, port) {
      if (ctl.dropNext) {
        ctl.dropNext = false;
        ctl.dropped++;
        return;
      }
      inner.send(data, address, port);
    },
    close: () => inner.close(),
  };
  return { transport, ctl };
}

function asFrame(x: FirmwareFrame | LinkEvent): FirmwareFrame {
  if (x.kind !== "frame") throw new Error(`expected a frame, got ${JSON.stringify(x)}`);
  return x;
}

describe.skipIf(process.env.SITL_SMOKE !== "1")("ArduPilotJsonLink against ArduPlane SITL", () => {
  test("lockstep, a lost reply answered from the duplicate, PWM mapped once outputs start", async () => {
    const { transport, ctl } = lossy(await openUdpTransport(FDM_PORT, "127.0.0.1"));
    const link = new ArduPilotJsonLink(transport, { outputMap: MAP, timeoutMs: 5000 });
    try {
      // 1. The first frame. SITL may still be starting; allow a few timeouts.
      let first: FirmwareFrame | undefined;
      for (let i = 0; i < 6 && first === undefined; i++) {
        const x = await link.nextFrame();
        if (x.kind === "frame") first = x;
      }
      if (first === undefined) throw new Error("no frame from SITL within 30 s");
      expect(first.frameRateHz).toBe(1200);
      let t = first.dtS;
      link.reply(restSensors(t), RC);

      // 2. Lockstep until the firmware drives its outputs (PWM 0 until then), at most 40 s of
      // simulated time. Every frame must be the next one: no gaps, no restarts.
      let prev = first;
      let live: FirmwareFrame | undefined;
      for (let i = 0; i < 48_000 && live === undefined; i++) {
        const f = asFrame(await link.nextFrame());
        expect(f.frameCount).toBe(prev.frameCount + 1);
        expect(f.missedFrames).toBe(0);
        t += f.dtS;
        link.reply(restSensors(t), RC);
        if (f.raw.some((p) => p !== 0)) live = f;
        prev = f;
      }
      if (live === undefined) throw new Error("SITL sent only PWM 0 for 40 s of sim time");
      expect(live.actuators).toEqual(pwmToActuators(live.raw, MAP));
      for (const v of Object.values(live.actuators)) {
        expect(Number.isFinite(v)).toBe(true);
      }

      // 3. Lose one reply. SITL re-sends the frame after ~1.1 s, the link answers the duplicate
      // with the previous reply, and SITL moves on to the next frame.
      const lost = asFrame(await link.nextFrame());
      t += lost.dtS;
      ctl.dropNext = true;
      link.reply(restSensors(t), RC);
      expect(ctl.dropped).toBe(1);
      const t0 = performance.now();
      const after = asFrame(await link.nextFrame());
      const waitedMs = performance.now() - t0;
      expect(after.frameCount).toBe(lost.frameCount + 1);
      expect(waitedMs).toBeGreaterThan(500);
      t += after.dtS;
      link.reply(restSensors(t), RC);

      const stats = link.stats();
      expect(stats.duplicatesResent).toBeGreaterThanOrEqual(1);
      expect(stats).toMatchObject({ missedFrames: 0, resets: 0, invalidPackets: 0 });
      console.info(
        `link-sitl: frames ${first.frameCount}..${after.frameCount}, outputs live at frame ` +
          `${live.frameCount} pwm ${JSON.stringify(live.raw)} → ${JSON.stringify(live.actuators)}, ` +
          `lost reply recovered after ${waitedMs.toFixed(0)} ms, stats ${JSON.stringify(stats)}`,
      );
    } finally {
      await link.close();
    }
  }, 120_000);
});
