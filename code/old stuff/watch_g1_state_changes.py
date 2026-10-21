#!/usr/bin/env python3

import time
from collections import Counter

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

last = None


def summarize(msg):
    motors = msg.motor_state[:29]

    return {
        "mode_machine": int(msg.mode_machine),
        "mode_pr": int(msg.mode_pr),
        "motor_modes": dict(Counter(int(m.mode) for m in motors)),
        "motorstates": dict(Counter(int(m.motorstate) for m in motors)),
        "reserve_2": dict(Counter(int(m.reserve[2]) for m in motors)),
        "mean_abs_tau": sum(abs(float(m.tau_est)) for m in motors) / len(motors),
        "mean_abs_dq": sum(abs(float(m.dq)) for m in motors) / len(motors),
        "powered_motors": sum(float(m.vol) > 1.0 for m in motors),
    }


def callback(msg):
    global last

    current = summarize(msg)

    if last is None or current != last:
        print("\nSTATE CHANGE")
        for key, value in current.items():
            print(f"{key}: {value}")
        last = current


ChannelFactoryInitialize(0, "enP8p1s0")

subscriber = ChannelSubscriber("rt/lowstate", LowState_)
subscriber.Init(callback, 10)

print("Watching state changes. Switch running/damping/zero torque.")
while True:
    time.sleep(1)
