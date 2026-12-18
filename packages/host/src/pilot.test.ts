import { describe, expect, test } from "vitest";
import { HoverScript } from "./pilot.js";

/** Runs the script at 100 Hz with a scripted height; returns the inputs by time. */
function fly(script: HoverScript, until: number, height: (t: number) => number) {
  const log: { t: number; phase: string; throttle: number; arm: boolean }[] = [];
  for (let i = 0; i <= until * 100; i++) {
    const t = i / 100;
    current = height(t);
    const p = script.latest(t);
    log.push({ t, phase: script.phase, throttle: p.throttle, arm: p.buttons.arm });
  }
  return log;
}
let current = 0;

describe("HoverScript", () => {
  test("arm, climb, hover, descend, land, disarm, in that order", () => {
    // Height profile: on the ground until 12 s, then 1 m/s up to 3 m, held until 30 s, down to 0 at 33 s.
    const h = (t: number) =>
      t < 12 ? 0 : t < 15 ? t - 12 : t < 30 ? 3 : t < 33 ? 3 - (t - 30) : 0;
    const s = new HoverScript({ heightM: () => current, armAtS: 10 });
    const log = fly(s, 40, h);
    const at = (t: number) => log[Math.round(t * 100)];

    expect(at(9.99)).toMatchObject({ phase: "wait", throttle: 0, arm: false });
    expect(at(10)).toMatchObject({ phase: "arm", throttle: 0, arm: true });
    // Climb after 2 s of spool-up, full climb stick until 1 m below the target.
    expect(at(12)).toMatchObject({ phase: "climb", throttle: 0.75, arm: true });
    expect(at(13.5)?.throttle).toBe(0.75);
    // Easing in over the last 1.5 m: at 2 m, 0.5 + 0.25 · 1 / 1.5 = 0.6667; at 2.8 m clamped to 0.6.
    expect(at(14)?.throttle).toBeCloseTo(0.5 + 0.25 / 1.5, 12);
    expect(at(14.8)?.throttle).toBe(0.6);
    // Hover from reaching 3 m, mid stick, for 10 s.
    expect(at(15)).toMatchObject({ phase: "hover", throttle: 0.5 });
    expect(s.phaseStartS.hover).toBe(15);
    expect(at(24.99)?.phase).toBe("hover");
    expect(at(25)).toMatchObject({ phase: "descend", throttle: 0.35 });
    // Down below 5 cm at 32.95 s; landed after 1 s on the ground, disarmed 2 s later.
    expect(at(33.9)?.phase).toBe("descend");
    expect(at(34)).toMatchObject({ phase: "landed", throttle: 0, arm: true });
    expect(at(36)).toMatchObject({ phase: "disarmed", throttle: 0, arm: false });
    expect(s.done).toBe(true);
  });

  test("a refused arm: switch down for 2 s, then up again, climb once the props spin", () => {
    let spinning = false;
    const s = new HoverScript({ heightM: () => 0, armAtS: 1, propsSpinning: () => spinning });
    const arm: boolean[] = [];
    for (let i = 0; i <= 1000; i++) {
      const t = i / 100;
      // The firmware arms on the second try only (switch up again at 5 s).
      spinning = t >= 5.5;
      arm.push(s.latest(t).buttons.arm);
    }
    // Up at 1 s, no spin by 3 s → down 3..5 s → up at 5 s, spinning by 7 s → climb.
    expect(arm[200]).toBe(true);
    expect(arm[400]).toBe(false);
    expect(arm[600]).toBe(true);
    expect(s.armAttempts).toBe(1);
    expect(s.phaseStartS.climb).toBeCloseTo(7, 1);
    expect(s.phase).toBe("climb");
  });

  test("bouncing on touchdown restarts the one-second wait", () => {
    const h = (t: number) => (t < 0.5 ? 0 : t < 1 ? 0.1 : 0);
    const s = new HoverScript({ heightM: () => current, armAtS: 0 });
    // Start in the descent, touching down at once.
    s.phase = "descend";
    s.phaseStartS.descend = 0;
    const log = fly(s, 3, h);
    // Down from 0 s, bounced 0.5..1 s, down again from 1 s → landed at 2 s, not at 1 s.
    expect(log[100]?.phase).toBe("descend");
    expect(log[199]?.phase).toBe("descend");
    expect(log[200]?.phase).toBe("landed");
  });

  test("stick checks: out, back, settle, one after the other, then the descent", () => {
    const s = new HoverScript({
      heightM: () => current,
      armAtS: 0,
      hoverS: 1,
      checks: [
        { axis: "pitch", stick: -0.3, holdS: 0.5, settleS: 1 },
        { axis: "yaw", stick: 0.4, holdS: 0.25, settleS: 0.5 },
      ],
    });
    current = 3;
    const inputs = Array.from({ length: 1001 }, (_, i) => s.latest(i / 100));
    const c0 = s.phaseStartS.checks as number;
    // Armed at 0, climbing from 2 s, at the height at once, 1 s of hover.
    expect(c0).toBeCloseTo(3.01, 1);
    // Sampled mid-way through each part, relative to the start of the checks.
    const at = (dt: number) => inputs[Math.round((c0 + dt) * 100)];
    expect(at(0.25)).toMatchObject({ pitch: -0.3, roll: 0, yaw: 0, throttle: 0.5 });
    expect(at(0.75)).toMatchObject({ pitch: 0.3, yaw: 0 });
    expect(at(1.5)).toMatchObject({ pitch: 0, yaw: 0, throttle: 0.5 });
    expect(at(2.1)).toMatchObject({ pitch: 0, yaw: 0.4 });
    expect(at(2.4)).toMatchObject({ pitch: 0, yaw: -0.4 });
    expect(at(2.75)).toMatchObject({ pitch: 0, yaw: 0 });
    expect(s.phaseStartS.descend).toBeCloseTo(c0 + 3, 1);
    expect(at(3.1)).toMatchObject({ pitch: 0, yaw: 0, roll: 0, throttle: 0.35 });
  });
});
