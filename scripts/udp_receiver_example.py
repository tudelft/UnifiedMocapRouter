#!/usr/bin/env python3
"""Minimal example receiver for UnifiedMocapRouter's binary 'udp' agent.

Start the router in one terminal (no cameras required):
  ./build/mocap-router test udp --test_freq 200 --test_motion \
      -f 20 --filter_twist 10 -c ned -r far -s 1 -n far \
      -i 127.0.0.1 -p 5005 --ac_id 42

Then run this script in another terminal:
  python3 scripts/udp_receiver_example.py --port 5005
"""

import argparse
import socket
import struct

# Binary wire layout sent by UdpAgent (little-endian x86_64 / aarch64):
#   uint32_t ac_id            (4 bytes)
#   pose_t:  uint64_t timeUs  (8 bytes) + 7 floats x,y,z,qx,qy,qz,qw (28 bytes) + 4 bytes struct tail padding = 40 bytes
#   twist_t: uint64_t timeUs  (8 bytes) + 6 floats vx,vy,vz,wx,wy,wz (24 bytes) = 32 bytes
# Total packet size = 4 + 40 + 32 = 76 bytes.
PACKET_FORMAT = "<IQfffffff4xQffffff"
PACKET_SIZE = struct.calcsize(PACKET_FORMAT)


def main() -> None:
    parser = argparse.ArgumentParser(description="Receive pose + twist packets from mocap-router udp agent")
    parser.add_argument("--bind", default="0.0.0.0", help="Local address to bind (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=5005, help="UDP port to listen on (default: 5005)")
    parser.add_argument("--count", type=int, default=0, help="Exit after N packets (0 = run until Ctrl+C)")
    args = parser.parse_args()

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((args.bind, args.port))
        print(f"Listening for mocap-router UDP packets ({PACKET_SIZE} bytes) on {args.bind}:{args.port} ... (Ctrl+C to stop)")

        received = 0
        try:
            while args.count <= 0 or received < args.count:
                data, addr = sock.recvfrom(256)
                if len(data) != PACKET_SIZE:
                    print(f"Ignoring packet of unexpected size {len(data)} from {addr} (expected {PACKET_SIZE})")
                    continue

                (
                    ac_id,
                    pose_t_us, x, y, z, qx, qy, qz, qw,
                    twist_t_us, vx, vy, vz, wx, wy, wz,
                ) = struct.unpack(PACKET_FORMAT, data)

                received += 1
                print(
                    f"[ac={ac_id} t={pose_t_us * 1e-6:10.3f}s] "
                    f"pos=({x:+6.3f}, {y:+6.3f}, {z:+6.3f}) m | "
                    f"quat=({qw:+6.3f}, {qx:+6.3f}, {qy:+6.3f}, {qz:+6.3f}) | "
                    f"vel=({vx:+6.3f}, {vy:+6.3f}, {vz:+6.3f}) m/s | "
                    f"rate_body=({wx:+6.3f}, {wy:+6.3f}, {wz:+6.3f}) rad/s"
                )
        except KeyboardInterrupt:
            print("\nStopped.")


if __name__ == "__main__":
    main()
