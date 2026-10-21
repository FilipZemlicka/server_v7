"""Exercise the real controller methods with DDS and background threads stubbed.

AST loading avoids importing SDK clients or connecting to robot hardware.
"""
import ast
import copy
from pathlib import Path
from types import SimpleNamespace
import threading
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
SOURCES = (
    'g1_robot_command_receiver.py',
    'new_nx/services/control/robot_command_receiver.py',
    'g1_nx/arm_controller.py',
)


class Publisher:
    def __init__(self, *args):
        self.messages = []

    def Init(self, *args):
        pass

    def Write(self, msg):
        self.messages.append(copy.deepcopy(msg))


def message():
    return SimpleNamespace(motor_cmd=[SimpleNamespace(
        mode=0, q=0., dq=0., tau=0., kp=0., kd=0.) for _ in range(35)])


def controller(source, walking=False):
    namespace = dict(
        argparse=SimpleNamespace(Namespace=SimpleNamespace),
        threading=SimpleNamespace(Lock=threading.Lock, Thread=lambda **kw:
                                  SimpleNamespace(start=lambda: None)),
        time=time, ChannelPublisher=Publisher, ChannelSubscriber=Publisher,
        CRC=lambda: SimpleNamespace(Crc=lambda msg: 0),
        unitree_hg_msg_dds__LowCmd_=message, LowCmd_=object, LowState_=object,
    )
    nodes = [ast.ImportFrom(module='__future__', names=[
        ast.alias(name='annotations')], level=0)]
    for path in (ROOT / 'g1_nx/constants.py', ROOT / source):
        for node in ast.parse(path.read_text()).body:
            if isinstance(node, ast.Assign) and any(
                isinstance(target, ast.Name) and target.id in {
                    'ARM_JOINTS', 'WAIST_JOINTS', 'WAIST_LIMITS', 'ARM_WEIGHT_INDEX'
                } for target in node.targets
            ):
                nodes.append(node)
            if isinstance(node, ast.ClassDef) and node.name == 'G1RawArmController':
                nodes.append(node)
    exec(compile(ast.fix_missing_locations(ast.Module(body=nodes, type_ignores=[])),
                 source, 'exec'), namespace)
    cls = namespace['G1RawArmController']
    args = SimpleNamespace(arm_control_hz=50., arm_weight_rate=.35,
                           arm_joint_speed=.5, waist_joint_speed=.2,
                           arm_kp=60., arm_kd=1.5, waist_kp=200., waist_kd=5.)
    kwargs = {} if source == SOURCES[0] else dict(walking_active_callback=lambda: walking)
    obj = cls(args, threading.Event(), **kwargs)
    state = SimpleNamespace(motor_state=[SimpleNamespace(q=.1) for _ in range(35)])
    obj._lowstate_callback(state)
    obj.enable()
    return obj


class WaistTargetsTest(unittest.TestCase):
    def test_no_waist_command_preserves_existing_behavior(self):
        for source in SOURCES:
            for walking in (False, True):
                with self.subTest(source=source, walking=walking):
                    obj = controller(source, walking)
                    obj.set_targets({'left_elbow': .3})
                    obj._publish_cycle(.02)
                    self.assertEqual(obj.waist_target_q, {})
                    self.assertEqual(obj.waist_hold_q, dict.fromkeys(
                        ('waist_yaw', 'waist_roll', 'waist_pitch'), .1))
                    for index in (12, 13, 14):
                        motor = obj.msg.motor_cmd[index]
                        released = source == SOURCES[2] and walking
                        self.assertEqual(motor.mode, 0 if released else 1)
                        self.assertEqual(motor.q, 0. if released else .1)

    def test_explicit_targets_ramp_and_persist(self):
        for source in SOURCES:
            for walking in (False, True):
                with self.subTest(source=source, walking=walking):
                    obj = controller(source, walking)
                    obj.set_targets({'waist_yaw': .15, 'waist_pitch': 0.})
                    obj._publish_cycle(.02)
                    self.assertAlmostEqual(obj.msg.motor_cmd[12].q, .104)
                    self.assertAlmostEqual(obj.msg.motor_cmd[14].q, .096)
                    self.assertEqual(obj.msg.motor_cmd[12].mode, 1)
                    obj.set_targets({'left_elbow': .2})
                    for _ in range(100):
                        obj._publish_cycle(.02)
                    self.assertAlmostEqual(obj.msg.motor_cmd[12].q, .15)
                    self.assertAlmostEqual(obj.msg.motor_cmd[14].q, 0.)
                    self.assertEqual(obj.waist_hold_q['waist_roll'], .1)
                    self.assertEqual(obj.snapshot()['waist_target_q'],
                                     {'waist_yaw': .15, 'waist_pitch': 0.})

    def test_invalid_packet_is_atomic(self):
        for source in SOURCES:
            for bad in ({'waist_pitch': .53}, {'waist_roll': -.53},
                        {'waist_yaw': 2.7}, {'waist_yaw': float('nan')},
                        {'waist_pitch': float('inf')}, {'unknown': 0.}):
                with self.subTest(source=source, bad=bad):
                    obj = controller(source)
                    before = obj.snapshot()
                    with self.assertRaises(ValueError):
                        obj.set_targets({'left_elbow': .3, 'waist_yaw': .2, **bad})
                    after = obj.snapshot()
                    for key in ('target_q', 'waist_target_q', 'waist_hold_q'):
                        self.assertEqual(before[key], after[key])

    def test_enable_resets_targets_and_disabled_rejects_commands(self):
        for source in SOURCES:
            with self.subTest(source=source):
                obj = controller(source)
                obj.set_targets({'waist_yaw': .2})
                obj.disable()
                with self.assertRaises(PermissionError):
                    obj.set_targets({'waist_yaw': 0.})
                obj.enable()
                self.assertEqual(obj.waist_target_q, {})
                self.assertEqual(obj.waist_hold_q['waist_yaw'], .1)


if __name__ == '__main__':
    unittest.main()
