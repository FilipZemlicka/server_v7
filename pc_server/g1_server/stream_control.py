"""UDP control of LiDAR and RealSense senders."""
from __future__ import annotations
import json
import socket
import time
from .state import FRAME_CONDITION, LATEST

def _send_one(target, streams):
    message = {
        "schema": "g1_stream_control_v1",
        "streams": streams,
        "time_unix": time.time(),
    }
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(1.0)
    try:
        sock.sendto(json.dumps(message).encode(), target)
        raw, _ = sock.recvfrom(4096)
        return json.loads(raw.decode()), None
    except socket.timeout:
        return None, f"sender {target[0]}:{target[1]} did not acknowledge"
    finally:
        sock.close()


def send_control(streams: dict, control_targets: dict) -> dict:
    merged = {}
    errors = []

    if "d455_camera" in streams:
        requested = bool(streams["d455_camera"])
        reply, err = _send_one(
            control_targets["d455"],
            {"d455_camera": requested},
        )
        merged.update(
            (reply or {}).get("streams", {"d455_camera": requested})
        )
        if err:
            errors.append(err)

    if "lidar" in streams:
        reply, err = _send_one(
            control_targets["lidar"],
            {"lidar": streams["lidar"]},
        )
        merged.update(
            (reply or {}).get("streams", {"lidar": streams["lidar"]})
        )
        if err:
            errors.append(err)

    rs = {
        key: streams[key]
        for key in ("rgbd", "camera")
        if key in streams
    }
    if rs:
        reply, err = _send_one(control_targets["realsense"], rs)
        merged.update((reply or {}).get("streams", rs))
        if err:
            errors.append(err)

    with FRAME_CONDITION:
        LATEST["streams"].update(merged)
        if streams.get("lidar") is False:
            LATEST["lidar"] = None
        if streams.get("rgbd") is False:
            LATEST["rgbd"] = None
        if streams.get("camera") is False:
            LATEST["camera"] = None
        if streams.get("d455_camera") is False:
            LATEST["d455_camera"] = None
            FRAME_CONDITION.notify_all()
        current = dict(LATEST["streams"])

    output = {"ok": not errors, "streams": current}
    if errors:
        output["error"] = "; ".join(errors)
    return output
