// Records real servo packets from ArduPlane SITL into a JSON fixture for the FirmwareLink tests.
//
// Run it in the SITL container's network namespace, with SITL started on the JSON backend:
//   scripts/sitl.sh start --name drone-sim-sitl-rec --params docker/sitl/params/smoke.parm
//   DRONE_SIM_NODE_NETWORK=container:drone-sim-sitl-rec scripts/node.sh \
//     node packages/firmware-ardupilot/scripts/record-servo-packets.mjs \
//     packages/firmware-ardupilot/src/fixtures/servo-packets.json
//   scripts/sitl.sh stop --name drone-sim-sitl-rec
//
// It records the raw bytes of: the first packet, SITL's re-send of it (no reply for ~1.1 s), and the
// first and last few frames of a lockstep run answered with an at-rest reply. Nothing is decoded
// beyond frame_count, so the fixture is what SITL put on the wire.
import { createSocket } from "node:dgram";
import { writeFileSync } from "node:fs";

const out = process.argv[2];
if (out === undefined) {
  console.error("usage: record-servo-packets.mjs OUTPUT.json [STEPS]");
  process.exit(2);
}

const FDM_PORT = 9002;
// Default 24000: 20 s of simulated time at SITL's default 1200 Hz. The firmware sends PWM 0 on
// every channel until its outputs are initialised a few seconds into the run.
const STEPS = Number(process.argv[3] ?? 24000);
const KEEP = 5;

const socket = createSocket("udp4");
const waiting = [];
const inbox = [];
socket.on("message", (msg, rinfo) => {
  const item = { msg: Buffer.from(msg), rinfo };
  const w = waiting.shift();
  if (w) w(item);
  else inbox.push(item);
});
const next = () => {
  const item = inbox.shift();
  if (item) return Promise.resolve(item);
  return new Promise((resolve, reject) => {
    const timer = setTimeout(() => reject(new Error("no packet from SITL within 30 s")), 30_000);
    waiting.push((x) => {
      clearTimeout(timer);
      resolve(x);
    });
  });
};
const frameCount = (msg) => msg.readUInt32LE(4);
const restReply = (t) =>
  `${JSON.stringify({
    timestamp: t,
    imu: { gyro: [0, 0, 0], accel_body: [0, 0, -9.80665] },
    position: [0, 0, 0],
    velocity: [0, 0, 0],
    quaternion: [1, 0, 0, 0],
  })}\n`;
const send = (line, rinfo) =>
  new Promise((resolve, reject) =>
    socket.send(line, rinfo.port, rinfo.address, (e) => (e ? reject(e) : resolve())),
  );

await new Promise((resolve) => socket.bind(FDM_PORT, "127.0.0.1", resolve));
const packets = [];
const record = (note, msg) =>
  packets.push({ note, frameCount: frameCount(msg), hex: msg.toString("hex") });

const first = await next();
record("first packet after SITL start", first.msg);
const resent = await next();
record("re-send of the first packet, no reply in between", resent.msg);

let t = 0;
let current = resent;
await send(restReply(t), current.rinfo);
let steps = 0;
const tail = [];
while (steps < STEPS) {
  const r = await next();
  if (frameCount(r.msg) === frameCount(current.msg)) {
    await send(restReply(t), r.rinfo);
    continue;
  }
  steps++;
  if (steps < KEEP) record(`lockstep frame ${steps}`, r.msg);
  tail.push(r.msg);
  if (tail.length > KEEP) tail.shift();
  t += 1 / r.msg.readUInt16LE(2);
  current = r;
  await send(restReply(t), current.rinfo);
}
tail.forEach((msg, i) => {
  record(`lockstep frame ${STEPS - tail.length + 1 + i}`, msg);
});
socket.close();

writeFileSync(
  out,
  `${JSON.stringify(
    {
      source:
        "ArduPlane Plane-4.7.3 SITL (docker/sitl), params docker/sitl/params/smoke.parm, " +
        "recorded by packages/firmware-ardupilot/scripts/record-servo-packets.mjs",
      packets,
    },
    null,
    2,
  )}\n`,
);
console.log(`recorded ${packets.length} packets to ${out}`);
