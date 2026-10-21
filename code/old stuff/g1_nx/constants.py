"""Protocol constants, FSM identifiers and motor mappings."""

SCHEMA_COMMAND = "g1_robot_command_v1"
SCHEMA_ACK = "g1_robot_command_ack_v1"

FSM_ZERO_TORQUE = 0
FSM_DAMPING = 1
FSM_SEATED = 3
FSM_LOCKED_STANDING = 4
FSM_REGULAR = 501
FSM_RUNNING = 802
MOVEMENT_FSMS = {FSM_REGULAR, FSM_RUNNING}

FSM_NAMES = {
    FSM_ZERO_TORQUE: "zero_torque",
    FSM_DAMPING: "damping",
    FSM_SEATED: "seated",
    FSM_LOCKED_STANDING: "locked_standing",
    FSM_REGULAR: "regular",
    FSM_RUNNING: "running",
}

ALWAYS_ALLOWED = {
    "status", "arm", "disarm", "stop", "damp", "walk_disable",
    "arm_raw_disable",
}
MOTION_ACTIONS = {"velocity", "arm_raw_set_targets"}
POSTURE_ACTIONS = {
    "zero_torque", "locked_standing", "regular_mode", "running_mode",
    "sit", "walk_enable", "set_speed_tier", "arm_raw_enable",
}
KNOWN_ACTIONS = ALWAYS_ALLOWED | MOTION_ACTIONS | POSTURE_ACTIONS

PRIORITY = {
    "damp": 0, "zero_torque": 0, "stop": 1, "disarm": 1,
    "walk_disable": 1, "arm": 3, "walk_enable": 4,
    "regular_mode": 5, "running_mode": 5, "locked_standing": 5,
    "sit": 5, "set_speed_tier": 6, "arm_raw_enable": 4,
    "arm_raw_disable": 1,
}

ARM_JOINTS = {
    "left_shoulder_pitch": 15, "left_shoulder_roll": 16,
    "left_shoulder_yaw": 17, "left_elbow": 18,
    "left_wrist_roll": 19, "left_wrist_pitch": 20,
    "left_wrist_yaw": 21, "right_shoulder_pitch": 22,
    "right_shoulder_roll": 23, "right_shoulder_yaw": 24,
    "right_elbow": 25, "right_wrist_roll": 26,
    "right_wrist_pitch": 27, "right_wrist_yaw": 28,
}
WAIST_JOINTS = {"waist_yaw": 12, "waist_roll": 13, "waist_pitch": 14}
# Position limits from the local G1 29-DoF URDF (radians).
WAIST_LIMITS = {
    "waist_yaw": (-2.618, 2.618),
    "waist_roll": (-0.52, 0.52),
    "waist_pitch": (-0.52, 0.52),
}
ARM_WEIGHT_INDEX = 29
