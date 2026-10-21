#!/usr/bin/env python3
"""Minimal standalone viewer for the G1 D455 fragmented UDP stream."""
from __future__ import annotations

import argparse
import json
import socket
import struct
import time

import cv2
import numpy as np


MAGIC = b"D455"
PROTOCOL_VERSION = 1
PACKET_HEADER = struct.Struct("!4sBIHHHHQ")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Receive, reassemble and display the D455 UDP/JPEG stream "
            "without the G1 web server."
        )
    )
    parser.add_argument("--listen-ip", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=5011)
    parser.add_argument(
        "--nx-ip",
        default="192.168.124.102",
        help="NX address used to switch the D455 sender on and off",
    )
    parser.add_argument("--control-port", type=int, default=5012)
    parser.add_argument(
        "--no-control",
        action="store_true",
        help="do not send automatic ON/OFF commands to the NX",
    )
    parser.add_argument(
        "--frame-timeout-ms",
        type=float,
        default=200.0,
        help="discard an incomplete frame after this many milliseconds",
    )
    parser.add_argument(
        "--no-display",
        action="store_true",
        help="measure the stream without opening an OpenCV window",
    )
    return parser.parse_args()


def set_stream(nx_ip: str, control_port: int, enabled: bool) -> bool:
    message = {
        "schema": "g1_stream_control_v1",
        "streams": {"d455_camera": enabled},
        "time_unix": time.time(),
    }
    control = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    control.settimeout(1.0)
    try:
        control.sendto(json.dumps(message).encode("utf-8"), (nx_ip, control_port))
        raw, _ = control.recvfrom(4096)
        reply = json.loads(raw.decode("utf-8"))
        actual = bool(reply.get("streams", {}).get("d455_camera"))
        return actual == enabled
    except (OSError, ValueError, json.JSONDecodeError) as exc:
        print(f"D455 control {'ON' if enabled else 'OFF'} failed: {exc}")
        return False
    finally:
        control.close()


def main() -> int:
    args = parse_args()
    frame_timeout = max(0.01, args.frame_timeout_ms / 1000.0)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4_000_000)
    except OSError:
        pass
    sock.bind((args.listen_ip, args.port))
    sock.setblocking(False)

    assemblies: dict[tuple[str, int], dict] = {}
    packets = received_bytes = completed = incomplete = decode_errors = 0
    last_frame_id: int | None = None
    missing_frame_ids = 0
    previous = (0, 0, 0, 0, 0, 0)
    last_status = time.monotonic()
    latest_age_ms = 0.0
    latest_size = "-"

    print(f"Listening for D455 UDP on {args.listen_ip}:{args.port}")
    if not args.no_control:
        if set_stream(args.nx_ip, args.control_port, True):
            print(f"D455 sender on {args.nx_ip}:{args.control_port} switched ON")
        else:
            print("No ON acknowledgement; the viewer will continue listening")
    else:
        print("Automatic control disabled; switch the D455 sender on separately")
    if not args.no_display:
        print("Press q or Esc in the video window to stop.")

    try:
        while True:
            now = time.monotonic()
            got_packet = False

            # Drain all currently queued datagrams before updating the GUI.
            while True:
                try:
                    datagram, address = sock.recvfrom(2048)
                    got_packet = True
                except BlockingIOError:
                    break

                if len(datagram) < PACKET_HEADER.size:
                    continue
                try:
                    (
                        magic,
                        version,
                        frame_id,
                        fragment_index,
                        fragment_count,
                        width,
                        height,
                        timestamp_ns,
                    ) = PACKET_HEADER.unpack_from(datagram)
                except struct.error:
                    continue

                if (
                    magic != MAGIC
                    or version != PROTOCOL_VERSION
                    or not fragment_count
                    or fragment_count > 4096
                    or fragment_index >= fragment_count
                    or not width
                    or not height
                ):
                    continue

                packets += 1
                received_bytes += len(datagram)
                key = (address[0], frame_id)
                assembly = assemblies.get(key)
                if assembly is None:
                    assembly = {
                        "created": now,
                        "fragment_count": fragment_count,
                        "width": width,
                        "height": height,
                        "timestamp_ns": timestamp_ns,
                        "chunks": {},
                    }
                    assemblies[key] = assembly

                if assembly["fragment_count"] != fragment_count:
                    assemblies.pop(key, None)
                    incomplete += 1
                    continue

                assembly["chunks"][fragment_index] = datagram[PACKET_HEADER.size :]
                if len(assembly["chunks"]) != fragment_count:
                    continue

                try:
                    jpeg = b"".join(
                        assembly["chunks"][index]
                        for index in range(fragment_count)
                    )
                except KeyError:
                    continue
                assemblies.pop(key, None)

                encoded = np.frombuffer(jpeg, dtype=np.uint8)
                image = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
                if image is None:
                    decode_errors += 1
                    continue

                completed += 1
                if last_frame_id is not None:
                    difference = (frame_id - last_frame_id) & 0xFFFFFFFF
                    if 1 < difference < 0x80000000:
                        missing_frame_ids += difference - 1
                last_frame_id = frame_id
                latest_age_ms = max(0.0, (time.time_ns() - timestamp_ns) / 1_000_000)
                latest_size = f"{width}x{height}"

                if not args.no_display:
                    overlay = (
                        f"frame={frame_id}  {latest_size}  "
                        f"age={latest_age_ms:.0f} ms"
                    )
                    cv2.putText(
                        image,
                        overlay,
                        (12, 28),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.65,
                        (0, 255, 0),
                        2,
                        cv2.LINE_AA,
                    )
                    cv2.imshow("D455 direct UDP diagnostic", image)

            expired = [
                key
                for key, assembly in assemblies.items()
                if now - assembly["created"] > frame_timeout
            ]
            for key in expired:
                assemblies.pop(key, None)
                incomplete += 1

            if now - last_status >= 1.0:
                current = (
                    completed,
                    incomplete,
                    packets,
                    received_bytes,
                    decode_errors,
                    missing_frame_ids,
                )
                delta = tuple(value - old for value, old in zip(current, previous))
                elapsed = now - last_status
                previous = current
                last_status = now
                print(
                    f"fps={delta[0] / elapsed:5.1f} "
                    f"incomplete={delta[1]} missing_ids={delta[5]} "
                    f"decode_errors={delta[4]} "
                    f"packets/s={delta[2] / elapsed:6.0f} "
                    f"net={delta[3] * 8 / elapsed / 1_000_000:5.2f}Mbps "
                    f"age={latest_age_ms:5.0f}ms size={latest_size} "
                    f"open={len(assemblies)}",
                    flush=True,
                )

            if not args.no_display:
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break
            elif not got_packet:
                time.sleep(0.001)

    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
        if not args.no_control:
            if set_stream(args.nx_ip, args.control_port, False):
                print("D455 sender switched OFF")
        if not args.no_display:
            cv2.destroyAllWindows()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
