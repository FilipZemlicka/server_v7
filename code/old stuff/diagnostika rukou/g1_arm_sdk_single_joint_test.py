#!/usr/bin/env python3
"""Minimal diagnostic for Unitree G1 rt/arm_sdk.

The script does not change the robot FSM. It copies the current arm pose, takes
arm_sdk ownership gradually, moves exactly one selected arm joint by a small
relative delta, prints commanded/actual tracking, returns to the original pose,
and releases ownership.
"""
from __future__ import annotations
import argparse, sys, threading, time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient

JOINTS = {
    "left_shoulder_pitch": 15, "left_shoulder_roll": 16,
    "left_shoulder_yaw": 17, "left_elbow": 18,
    "left_wrist_roll": 19, "left_wrist_pitch": 20, "left_wrist_yaw": 21,
    "right_shoulder_pitch": 22, "right_shoulder_roll": 23,
    "right_shoulder_yaw": 24, "right_elbow": 25,
    "right_wrist_roll": 26, "right_wrist_pitch": 27, "right_wrist_yaw": 28,
}
WEIGHT_INDEX = 29

class State:
    def __init__(self):
        self.lock=threading.Lock(); self.msg=None
    def cb(self, msg):
        with self.lock: self.msg=msg
    def get(self):
        with self.lock: return self.msg

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--dds-iface', required=True)
    ap.add_argument('--joint', choices=JOINTS, default='left_elbow')
    ap.add_argument('--delta', type=float, default=0.10)
    ap.add_argument('--rate', type=float, default=50.0)
    ap.add_argument('--move-speed', type=float, default=0.15)
    ap.add_argument('--kp', type=float, default=40.0)
    ap.add_argument('--kd', type=float, default=1.5)
    args=ap.parse_args()
    if abs(args.delta) > 0.20:
        raise SystemExit('Refusing: use |--delta| <= 0.20 rad for diagnosis')

    ChannelFactoryInitialize(0, args.dds_iface)
    state=State()
    sub=ChannelSubscriber('rt/lowstate', LowState_); sub.Init(state.cb, 10)
    pub=ChannelPublisher('rt/arm_sdk', LowCmd_); pub.Init()
    loco=LocoClient(); loco.SetTimeout(1.0); loco.Init()
    try: print('GetFsmId:', loco.GetFsmId(), flush=True)
    except Exception as e: print('GetFsmId failed:', e, flush=True)

    deadline=time.monotonic()+3
    while state.get() is None and time.monotonic()<deadline: time.sleep(.02)
    initial=state.get()
    if initial is None: raise SystemExit('No rt/lowstate received')
    print('mode_machine=', getattr(initial,'mode_machine',None), 'mode_pr=', getattr(initial,'mode_pr',None), flush=True)
    print('IMPORTANT: FSM 0/1 (zero torque/damping) normally cannot execute arm motion.', flush=True)
    answer=input(f'Move {args.joint} by {args.delta:+.3f} rad? Type TEST: ')
    if answer != 'TEST': return 1

    cmd=unitree_hg_msg_dds__LowCmd_(); crc=CRC(); dt=1/max(args.rate,1)
    q0={name: float(initial.motor_state[idx].q) for name,idx in JOINTS.items()}
    qout=dict(q0); target=dict(q0); target[args.joint]+=args.delta

    def publish(weight):
        st=state.get()
        cmd.mode_machine=int(getattr(st,'mode_machine',0)); cmd.mode_pr=int(getattr(st,'mode_pr',0))
        cmd.motor_cmd[WEIGHT_INDEX].q=float(weight)
        for name,idx in JOINTS.items():
            m=cmd.motor_cmd[idx]; m.mode=1; m.q=qout[name]; m.dq=0.; m.tau=0.; m.kp=args.kp; m.kd=args.kd
        cmd.crc=crc.Crc(cmd); pub.Write(cmd)

    # Take ownership while holding current pose.
    for i in range(101): publish(i/100); time.sleep(dt)
    print('weight=1; moving test joint', flush=True)
    start=time.monotonic(); last_print=0
    while time.monotonic()-start < 3.0:
        max_step=args.move_speed*dt
        d=target[args.joint]-qout[args.joint]
        qout[args.joint]+=max(-max_step,min(max_step,d))
        publish(1.0)
        now=time.monotonic(); st=state.get(); actual=float(st.motor_state[JOINTS[args.joint]].q)
        if now-last_print>.2:
            print(f'cmd={qout[args.joint]:+.4f} actual={actual:+.4f} error={qout[args.joint]-actual:+.4f}', flush=True); last_print=now
        time.sleep(dt)

    # Return to original pose.
    target[args.joint]=q0[args.joint]
    start=time.monotonic()
    while time.monotonic()-start < 3.0:
        max_step=args.move_speed*dt; d=target[args.joint]-qout[args.joint]
        qout[args.joint]+=max(-max_step,min(max_step,d)); publish(1.0); time.sleep(dt)
    for i in range(100,-1,-1): publish(i/100); time.sleep(dt)
    print('Released arm_sdk weight to 0.', flush=True)
    return 0

if __name__=='__main__': raise SystemExit(main())
