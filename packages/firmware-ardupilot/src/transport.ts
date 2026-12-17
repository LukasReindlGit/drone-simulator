// The datagram transport under the ArduPilot link: real UDP in production, in-memory in tests.
import { createSocket } from "node:dgram";

export interface Datagram {
  data: Uint8Array;
  address: string;
  port: number;
}

export interface DatagramTransport {
  /** Registers the one handler for received datagrams. */
  onMessage(handler: (d: Datagram) => void): void;
  /** Registers the one handler for send or socket errors. */
  onError(handler: (e: Error) => void): void;
  send(data: Uint8Array, address: string, port: number): void;
  close(): Promise<void>;
}

/**
 * A UDP socket bound to `address:port`. Bind to the address SITL sends to (its `--model JSON:<ip>`
 * target); 127.0.0.1 when SITL shares the host's network namespace.
 */
export async function openUdpTransport(
  port: number,
  address: string,
): Promise<DatagramTransport & { localPort: number }> {
  const socket = createSocket("udp4");
  let onError: (e: Error) => void = () => {};
  socket.on("error", (e) => onError(e));
  await new Promise<void>((resolve, reject) => {
    socket.once("error", reject);
    socket.bind(port, address, () => {
      socket.off("error", reject);
      resolve();
    });
  });
  return {
    localPort: socket.address().port,
    onMessage(handler) {
      socket.on("message", (msg, rinfo) =>
        handler({ data: msg, address: rinfo.address, port: rinfo.port }),
      );
    },
    onError(handler) {
      onError = handler;
    },
    send(data, toAddress, toPort) {
      socket.send(data, toPort, toAddress, (e) => {
        if (e) onError(e);
      });
    },
    close() {
      return new Promise<void>((resolve) => socket.close(() => resolve()));
    },
  };
}
