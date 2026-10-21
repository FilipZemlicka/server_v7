"""TCP media receiver for camera and point-cloud payloads."""
from __future__ import annotations
import json
import socket
import struct
import threading
import time
import zlib
from .state import FRAME_CONDITION, LATEST, LATEST_LOCK

D455_MAGIC = b"D455"
D455_PROTOCOL_VERSION = 1
D455_PACKET_HEADER = struct.Struct("!4sBIHHHHQ")

def recv_exact(sock: socket.socket, count: int) -> bytes:
    chunks = []
    remaining = count
    while remaining:
        chunk = sock.recv(remaining)
        if not chunk:
            raise ConnectionError("connection closed")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def media_client(
    conn: socket.socket,
    address,
    camera_key_override: str | None = None,
) -> None:
    print(f"MEDIA connected: {address[0]}")
    try:
        while True:
            header_len = struct.unpack("!I", recv_exact(conn, 4))[0]
            if header_len > 65536:
                raise ValueError("header too large")
            header = json.loads(recv_exact(conn, header_len).decode())

            payload_len = struct.unpack("!I", recv_exact(conn, 4))[0]
            if payload_len > 50_000_000:
                raise ValueError("payload too large")
            payload = recv_exact(conn, payload_len)

            kind = header.get("kind")
            source = header.get("source")

            with LATEST_LOCK:
                if kind == "camera":
                    if header.get("encoding") != "jpeg":
                        continue
                    camera_key = camera_key_override or (
                        "d455_camera" if source == "realsense_d455" else "camera"
                    )
                    LATEST[camera_key] = (header, payload)
                elif kind == "pointcloud" and source in ("lidar", "rgbd"):
                    if header.get("encoding") != "xyz_f32_zlib":
                        continue
                    decoded = zlib.decompress(payload)
                    LATEST[source] = (header, decoded)
    except Exception as exc:
        print(f"MEDIA disconnected: {address[0]}: {exc}")
    finally:
        conn.close()


def media_server(
    ip: str,
    port: int,
    stop: threading.Event,
    camera_key_override: str | None = None,
) -> None:
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((ip, port))
    sock.listen(4)
    sock.settimeout(0.5)
    label = f" ({camera_key_override})" if camera_key_override else ""
    print(f"MEDIA TCP: {ip}:{port}{label}")
    try:
        while not stop.is_set():
            try:
                conn, addr = sock.accept()
            except socket.timeout:
                continue
            threading.Thread(
                target=media_client,
                args=(conn, addr, camera_key_override),
                daemon=True,
            ).start()
    finally:
        sock.close()


def d455_udp_server(ip: str, port: int, stop: threading.Event) -> None:
    """Receive low-latency fragmented JPEG frames; incomplete frames are dropped."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4_000_000)
    except OSError:
        pass
    sock.bind((ip, port))
    sock.settimeout(0.25)
    assemblies: dict[tuple[str, int], dict] = {}
    completed = incomplete = packets = received_bytes = 0
    previous = (0, 0, 0, 0)
    last_status = time.monotonic()
    print(f"D455 UDP: {ip}:{port}")

    try:
        while not stop.is_set():
            now = time.monotonic()
            try:
                datagram, address = sock.recvfrom(2048)
            except socket.timeout:
                datagram = b""
                address = ("", 0)
            except OSError as exc:
                if not stop.is_set():
                    print(f"D455 UDP socket error: {exc}")
                continue

            if len(datagram) >= D455_PACKET_HEADER.size:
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
                    ) = D455_PACKET_HEADER.unpack_from(datagram)
                    if (
                        magic != D455_MAGIC
                        or version != D455_PROTOCOL_VERSION
                        or not fragment_count
                        or fragment_index >= fragment_count
                        or fragment_count > 4096
                        or not width
                        or not height
                    ):
                        raise ValueError("invalid D455 packet header")
                    packets += 1
                    received_bytes += len(datagram)
                    key = (address[0], frame_id)
                    assembly = assemblies.get(key)
                    if assembly is None:
                        assembly = {
                            "created": now,
                            "count": fragment_count,
                            "width": width,
                            "height": height,
                            "timestamp_ns": timestamp_ns,
                            "chunks": {},
                        }
                        assemblies[key] = assembly
                    if assembly["count"] != fragment_count:
                        assemblies.pop(key, None)
                        continue
                    assembly["chunks"][fragment_index] = datagram[
                        D455_PACKET_HEADER.size :
                    ]

                    if len(assembly["chunks"]) == fragment_count:
                        jpeg = b"".join(
                            assembly["chunks"][index]
                            for index in range(fragment_count)
                        )
                        assemblies.pop(key, None)
                        if len(jpeg) <= 20_000_000:
                            header = {
                                "schema": "g1_camera_frame_v1",
                                "kind": "camera",
                                "source": "realsense_d455",
                                "encoding": "jpeg",
                                "width": width,
                                "height": height,
                                "frame_id": frame_id,
                                "time_unix": timestamp_ns / 1_000_000_000,
                            }
                            with FRAME_CONDITION:
                                LATEST["d455_camera"] = (header, jpeg)
                                FRAME_CONDITION.notify_all()
                            completed += 1
                except (KeyError, ValueError, struct.error):
                    pass

            expired = [
                key
                for key, value in assemblies.items()
                if now - value["created"] > 0.20
            ]
            for key in expired:
                assemblies.pop(key, None)
                incomplete += 1

            if now - last_status >= 1.0:
                current = (completed, incomplete, packets, received_bytes)
                delta = tuple(a - b for a, b in zip(current, previous))
                previous = current
                last_status = now
                print(
                    "D455 UDP: "
                    f"frames={delta[0]}/s incomplete={delta[1]}/s "
                    f"packets={delta[2]}/s "
                    f"net={delta[3] * 8 / 1_000_000:.2f}Mbps"
                )
    finally:
        sock.close()
