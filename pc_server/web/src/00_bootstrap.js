import * as THREE from 'three';
    import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
    import URDFLoader from 'https://cdn.jsdelivr.net/npm/urdf-loader@0.12.6/src/URDFLoader.js';

/*
     * ============================================================
     * KONFIGURACE SOUŘADNICOVÝCH RÁMCŮ
     * ============================================================
     *
     * Celá scéna používá ROS konvenci:
     *   X dopředu
     *   Y doleva
     *   Z nahoru
     *
     * LiDAR data přicházejí ve frame_id "livox_frame".
     * Níže je výchozí korekce 180° kolem osy X.
     *
     * Až získáš přesnou TF transformaci:
     *   base_link <- livox_frame
     * nahraď LIDAR_TRANSLATION a LIDAR_ROTATION_RPY.
     */

    const ROBOT_Z_OFFSET = 0.82;

    const LIDAR_TRANSLATION = {
      x: 0.0,
      y: 0.0,
      z: 1.35
    };

    const LIDAR_ROTATION_RPY = {
      roll: 0.0,
      pitch: 0.0,
      yaw: 0.0
    };

    const RGBD_TRANSLATION = {
      x: 0.0,
      y: 0.0,
      z: 1.35
    };

    const RGBD_ROTATION_RPY = {
      roll: 0.0,
      pitch: -Math.PI/4,
      yaw: Math.PI/2
    };

    /*
     * Pokud se robot při zapnutí IMU otáčí opačně,
     * změň USE_IMU_CONJUGATE na true.
     */
    const USE_IMU_CONJUGATE = false;

    /*
     * Pevná korekce mezi IMU frame a URDF base frame.
     * Výchozí je jednotková rotace.
     */
    const IMU_CORRECTION_RPY = {
      roll: 0.0,
      pitch: 0.0,
      yaw: 0.0
    };

    const JOINTS = [
      'left_hip_pitch_joint',
      'left_hip_roll_joint',
      'left_hip_yaw_joint',
      'left_knee_joint',
      'left_ankle_pitch_joint',
      'left_ankle_roll_joint',

      'right_hip_pitch_joint',
      'right_hip_roll_joint',
      'right_hip_yaw_joint',
      'right_knee_joint',
      'right_ankle_pitch_joint',
      'right_ankle_roll_joint',

      'waist_yaw_joint',
      'waist_roll_joint',
      'waist_pitch_joint',

      'left_shoulder_pitch_joint',
      'left_shoulder_roll_joint',
      'left_shoulder_yaw_joint',
      'left_elbow_joint',
      'left_wrist_roll_joint',
      'left_wrist_pitch_joint',
      'left_wrist_yaw_joint',

      'right_shoulder_pitch_joint',
      'right_shoulder_roll_joint',
      'right_shoulder_yaw_joint',
      'right_elbow_joint',
      'right_wrist_roll_joint',
      'right_wrist_pitch_joint',
      'right_wrist_yaw_joint'
    ];

    const SPORT_MODES = {
      0: 'idle / default stand',
      1: 'balance stand',
      2: 'pose',
      3: 'locomotion',
      4: 'reserved',
      5: 'lie down',
      6: 'joint lock',
      7: 'damping',
      8: 'recovery stand',
      9: 'reserved',
      10: 'sit',
      11: 'front flip',
      12: 'front jump',
      13: 'front pounce'
    };

    const GAITS = {
      0: 'idle',
      1: 'trot',
      2: 'run',
      3: 'stairs up',
      4: 'stairs down',
      9: 'adjust'
    };

    const $ = id => document.getElementById(id);

    const fmt = (value, digits = 1, suffix = '') =>
      Number.isFinite(Number(value))
        ? `${Number(value).toFixed(digits)}${suffix}`
        : '—';
