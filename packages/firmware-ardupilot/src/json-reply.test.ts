import type { SensorFrame } from "@drone-sim/sensors";
import { describe, expect, test } from "vitest";
import { encodeReply } from "./json-reply.js";
import { NonFiniteValueError } from "./link.js";
import { restSensors } from "./test-helpers.js";

describe("encodeReply", () => {
  test("at rest: the required fields only, newline-framed, byte for byte", () => {
    expect(encodeReply(restSensors(0.5), [])).toBe(
      '{"timestamp":0.5,"imu":{"gyro":[0,0,0],"accel_body":[0,0,-9.80665]},' +
        '"position":[0,0,0],"velocity":[0,0,0],"quaternion":[1,0,0,0]}\n',
    );
  });

  test("optional battery, airspeed and rc_1..rc_n", () => {
    const s: SensorFrame = {
      ...restSensors(1),
      battery: { voltageV: 16.4, currentA: 2.5 },
      airspeedMps: 3.25,
    };
    expect(encodeReply(s, [1500, 1500, 1000, 1500])).toBe(
      '{"timestamp":1,"imu":{"gyro":[0,0,0],"accel_body":[0,0,-9.80665]},' +
        '"position":[0,0,0],"velocity":[0,0,0],"quaternion":[1,0,0,0],' +
        '"battery":{"voltage":16.4,"current":2.5},"airspeed":3.25,' +
        '"rc":{"rc_1":1500,"rc_2":1500,"rc_3":1000,"rc_4":1500}}\n',
    );
  });

  test("a tailsitter at 90° pitch goes out as a quaternion, never as Euler angles", () => {
    // Rotation by +90° about body y (pitch up): q = [cos 45°, 0, sin 45°, 0].
    const h = Math.SQRT1_2;
    const msg = JSON.parse(encodeReply({ ...restSensors(0), attitudeNedFrd: [h, 0, h, 0] }, []));
    expect(msg.quaternion).toEqual([h, 0, h, 0]);
    expect(msg.attitude).toBeUndefined();
  });

  test("frames pass through unchanged: NED position and velocity, FRD rates and specific force", () => {
    const msg = JSON.parse(
      encodeReply(
        {
          timeS: 2,
          gyroFrd: [0.1, -0.2, 0.3],
          accelFrd: [1, 2, -3],
          positionNed: [4, -5, -6],
          velocityNed: [0.5, 0, -1.5],
          attitudeNedFrd: [1, 0, 0, 0],
        },
        [],
      ),
    );
    expect(msg.imu).toEqual({ gyro: [0.1, -0.2, 0.3], accel_body: [1, 2, -3] });
    expect(msg.position).toEqual([4, -5, -6]);
    expect(msg.velocity).toEqual([0.5, 0, -1.5]);
  });

  test.each<[string, (s: SensorFrame) => SensorFrame, RcCase?]>([
    ["timestamp", (s) => ({ ...s, timeS: Number.NaN })],
    ["imu.gyro[1]", (s) => ({ ...s, gyroFrd: [0, Number.NaN, 0] })],
    ["imu.accel_body[2]", (s) => ({ ...s, accelFrd: [0, 0, Number.NEGATIVE_INFINITY] })],
    ["position[0]", (s) => ({ ...s, positionNed: [Number.POSITIVE_INFINITY, 0, 0] })],
    ["velocity[2]", (s) => ({ ...s, velocityNed: [0, 0, Number.NaN] })],
    ["quaternion[3]", (s) => ({ ...s, attitudeNedFrd: [1, 0, 0, Number.NaN] })],
    ["battery.current", (s) => ({ ...s, battery: { voltageV: 16, currentA: Number.NaN } })],
    ["airspeed", (s) => ({ ...s, airspeedMps: Number.POSITIVE_INFINITY })],
    ["rc.rc_2", (s) => s, [1500, Number.NaN]],
  ])("refuses a non-finite value at %s", (path, edit, rc = []) => {
    let err: unknown;
    try {
      encodeReply(edit(restSensors(0)), rc);
    } catch (e) {
      err = e;
    }
    expect(err).toBeInstanceOf(NonFiniteValueError);
    expect((err as NonFiniteValueError).path).toBe(path);
  });

  test("refuses more than 12 RC channels", () => {
    expect(() => encodeReply(restSensors(0), new Array(13).fill(1500))).toThrow(RangeError);
    expect(encodeReply(restSensors(0), new Array(12).fill(1500))).toContain('"rc_12":1500}');
  });
});

type RcCase = readonly number[];
