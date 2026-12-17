// ArduPilot SITL's servo packet (libraries/SITL/SIM_JSON.h, servo_packet_16 / servo_packet_32).

/** Magic number of the 16-channel servo packet (SIM_JSON.h). */
export const SERVO_MAGIC_16 = 18458;
/** Magic number of the 32-channel servo packet (SIM_JSON.h). */
export const SERVO_MAGIC_32 = 29569;
/** UDP port SITL sends servo packets to; replies go back to the sender (SIM_JSON.h). */
export const FDM_PORT = 9002;

export interface ServoPacket {
  frameRateHz: number;
  frameCount: number;
  /** PWM in µs per output channel, index 0 = SERVO1. 0 means the output is not running. */
  pwm: readonly number[];
}

/**
 * Decodes a servo packet: uint16 magic, uint16 frame_rate, uint32 frame_count, then 16 or 32
 * uint16 PWM values in µs. It is a raw C struct in host byte order; SITL runs on x86-64 or arm64,
 * both little-endian. Returns undefined for anything that is not a well-formed packet, including a
 * frame rate of 0, which would make the step 1/0.
 */
export function decodeServoPacket(buf: Uint8Array): ServoPacket | undefined {
  if (buf.length < 8) return undefined;
  const view = new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
  const magic = view.getUint16(0, true);
  const channels = magic === SERVO_MAGIC_16 ? 16 : magic === SERVO_MAGIC_32 ? 32 : 0;
  if (channels === 0 || buf.length !== 8 + 2 * channels) return undefined;
  const frameRateHz = view.getUint16(2, true);
  if (frameRateHz === 0) return undefined;
  const pwm: number[] = [];
  for (let i = 0; i < channels; i++) pwm.push(view.getUint16(8 + 2 * i, true));
  return { frameRateHz, frameCount: view.getUint32(4, true), pwm };
}
