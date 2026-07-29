"""TCP media receiver for camera and point-cloud payloads."""
from __future__ import annotations
import json
import socket
import struct
import threading
import zlib
from .state import LATEST, LATEST_LOCK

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


def media_client(conn: socket.socket, address) -> None:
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
                    LATEST["camera"] = (header, payload)
                elif kind == "pointcloud" and source in ("lidar", "rgbd"):
                    if header.get("encoding") != "xyz_f32_zlib":
                        continue
                    decoded = zlib.decompress(payload)
                    LATEST[source] = (header, decoded)
    except Exception as exc:
        print(f"MEDIA disconnected: {address[0]}: {exc}")
    finally:
        conn.close()


def media_server(ip: str, port: int, stop: threading.Event) -> None:
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((ip, port))
    sock.listen(4)
    sock.settimeout(0.5)
    print(f"MEDIA TCP: {ip}:{port}")
    try:
        while not stop.is_set():
            try:
                conn, addr = sock.accept()
            except socket.timeout:
                continue
            threading.Thread(
                target=media_client,
                args=(conn, addr),
                daemon=True,
            ).start()
    finally:
        sock.close()

