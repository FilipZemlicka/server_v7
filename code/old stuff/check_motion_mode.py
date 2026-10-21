#!/usr/bin/env python3

import time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient

ChannelFactoryInitialize(0, "enP8p1s0")

client = MotionSwitcherClient()
client.SetTimeout(2.0)
client.Init()

print("Methods:")
print([name for name in dir(client) if not name.startswith("_")])

while True:
    try:
        result = client.CheckMode()
        print("CheckMode:", repr(result))
    except TypeError as exc:
        print("CheckMode signature mismatch:", exc)
        break
    except Exception as exc:
        print("CheckMode error:", type(exc).__name__, exc)

    time.sleep(0.5)
