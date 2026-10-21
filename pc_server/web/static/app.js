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


/*
     * ============================================================
     * ROBOT COMMAND CONTROL
     * ============================================================
     */

    const robotControl = {
      armed: false,
      walkEnabled: false,
      connected: false,
      speedTier: 'low',
      currentFsm: null,
      currentFsmName: 'unknown',
      motionSwitcherMode: 'unknown',
      velocityEnabled: false,
      movementFsmId: null,
      movementFsmIds: [501, 802],
      keys: new Set(),
      pointerVector: null,
      motionTimer: null,
      motionRequestPending: false,
      motionStartedAt: 0,
      rampSpeed: 0.0,
      lastVectorKey: '',
      polling: false,
      armRawEnabled: false,
      armRawWeight: 0,
      armWaistOwner: 'arm_sdk_hold',
      armRawActual: {},
      armRawTarget: {},
      armRawLive: false,
      armRawSendTimer: null,
      armMode: 'raw',
      ikAvailable: false,
      ikPreviewPending: false,
      ikPreviewTimer: null,
      ikTargets: {left: null, right: null},
      ikSolutions: {left: null, right: null},
      collisionAvailable: false,
      collisionPending: false,
      collisionTimer: null,
      rawSafeTargets: null,
      lastCollision: null
    };

    function setControlPanelVisible(visible) {
      $('robotControlPanel').hidden = !visible;
      $('locomotionToggle').classList.toggle('selected', visible);
    }

    function movementFsmAllowed() {
      return robotControl.movementFsmIds.includes(
        robotControl.currentFsm
      );
    }

    function updateCommandControls() {
      $('commandLink').textContent =
        robotControl.connected ? 'připojeno' : 'odpojeno';
      $('commandLink').className =
        robotControl.connected ? 'ok' : 'bad';

      $('commandArmed').textContent =
        robotControl.armed ? 'ARMED' : 'DISARMED';
      $('commandArmed').className =
        robotControl.armed ? 'ok' : 'bad';

      $('commandWalk').textContent =
        robotControl.walkEnabled ? 'ENABLED' : 'DISABLED';
      $('commandWalk').className =
        robotControl.walkEnabled ? 'ok' : 'bad';

      $('armControl').textContent =
        robotControl.armed
          ? 'DISARM – zakázat ovládání'
          : 'ARM – povolit ovládání';

      $('walkControl').textContent = robotControl.walkEnabled
        ? 'DISABLE WALK – zastavit a zamknout chůzi'
        : 'ENABLE WALK – povolit chůzi';

      $('commandFsm').textContent =
        robotControl.currentFsm === null
          ? '—'
          : `${robotControl.currentFsm} – ${robotControl.currentFsmName}`;
      $('commandMotionMode').textContent = robotControl.motionSwitcherMode;
      $('commandProfile').textContent = robotControl.speedTier;

      const motionReady = (
        robotControl.armed &&
        robotControl.walkEnabled &&
        robotControl.velocityEnabled &&
        movementFsmAllowed()
      );

      for (const element of document.querySelectorAll('[data-requires-arm]')) {
        element.disabled = !robotControl.armed;
      }
      for (const element of document.querySelectorAll('[data-requires-motion]')) {
        element.disabled = !motionReady;
      }

      if (!robotControl.velocityEnabled) {
        $('movementAvailability').textContent =
          'Pohybové příkazy jsou na NX bezpečnostně vypnuté.';
      } else if (!movementFsmAllowed()) {
        $('movementAvailability').textContent =
          'Nejdřív přejdi do Regular FSM 501 nebo Running FSM 802.';
      } else if (!robotControl.walkEnabled) {
        $('movementAvailability').textContent =
          'FSM je připravený. ENABLE WALK převezme řízení; při držení směru rychlost roste z 0,3 na 0,8.';
      } else {
        $('movementAvailability').textContent =
          'Chůze aktivní. Rychlost roste o 0,1 každých 200 ms z 0,3 do 0,8; ztráta heartbeat vyvolá StopMove.';
      }
      $('speedLow').classList.toggle(
        'selected',
        robotControl.speedTier === 'low'
      );
      $('speedHigh').classList.toggle(
        'selected',
        robotControl.speedTier === 'high'
      );

      if ($('armPanelWalk')) {
        updateArmRawStatus();
      }
    }

    function applyCommandReply(reply, action = '') {
      robotControl.connected = Boolean(reply && (reply.state || reply._web));

      const state = reply?.state;
      if (state) {
        robotControl.armed = Boolean(state.armed);
        robotControl.walkEnabled = Boolean(state.walk_enabled);
        robotControl.speedTier =
          state.speed_tier || robotControl.speedTier;
        robotControl.currentFsm =
          Number.isInteger(state.current_fsm) ? state.current_fsm : null;
        robotControl.currentFsmName =
          state.current_fsm_name || 'unknown';
        robotControl.motionSwitcherMode =
          state.motion_switcher_mode || 'unknown';
        robotControl.velocityEnabled = Boolean(state.velocity_enabled);
        robotControl.movementFsmId =
          Number.isInteger(state.movement_fsm_id)
            ? state.movement_fsm_id
            : null;
        robotControl.movementFsmIds =
          Array.isArray(state.movement_fsm_ids)
            ? state.movement_fsm_ids
                .map(Number)
                .filter(Number.isInteger)
            : [501, 802];
        $('commandLast').textContent =
          state.last_action || action || '—';
        if (state.arm_raw) {
          robotControl.armRawEnabled = Boolean(state.arm_raw.enabled);
          robotControl.armRawWeight = Number(state.arm_raw.weight || 0);
          robotControl.armWaistOwner =
            state.arm_raw.waist_owner || 'arm_sdk_hold';
          robotControl.armRawActual = state.arm_raw.actual_q || {};
          robotControl.armRawTarget = state.arm_raw.target_q || robotControl.armRawTarget;
          updateArmRawStatus();
        }
      } else if (action) {
        $('commandLast').textContent = action;
      }

      const latency = reply?._web?.latency_ms;
      $('commandLatency').textContent =
        Number.isFinite(Number(latency))
          ? `${Number(latency).toFixed(0)} ms`
          : '—';

      if (reply?.error) {
        $('commandLast').textContent = reply.error;
      }

      if (!robotControl.armed || !robotControl.walkEnabled) {
        stopMotionLoop(false);
      }

      updateCommandControls();
    }

    async function sendRobotCommand(
      action,
      args = {},
      options = {}
    ) {
      const isMotion = action === 'velocity';

      if (isMotion && robotControl.motionRequestPending) {
        return null;
      }

      if (isMotion) {
        robotControl.motionRequestPending = true;
      }

      try {
        const response = await fetch(
          '/api/robot-command',
          {
            method: 'POST',
            headers: {
              'Content-Type': 'application/json'
            },
            body: JSON.stringify({
              action,
              args
            }),
            cache: 'no-store'
          }
        );

        const reply = await response.json();

        if (!options.silent || !reply.ok) {
          applyCommandReply(reply, action);
        } else if (reply.state) {
          robotControl.connected = true;
          robotControl.armed = Boolean(reply.state.armed);
          robotControl.walkEnabled = Boolean(reply.state.walk_enabled);
          robotControl.currentFsm = Number.isInteger(reply.state.current_fsm)
            ? reply.state.current_fsm
            : robotControl.currentFsm;
        }

        return reply;
      } catch (error) {
        robotControl.connected = false;
        $('commandLast').textContent = 'chyba spojení';
        updateCommandControls();
        return {
          ok: false,
          error: String(error)
        };
      } finally {
        if (isMotion) {
          robotControl.motionRequestPending = false;
        }
      }
    }

    async function refreshRobotCommandStatus() {
      if (
        robotControl.polling ||
        robotControl.motionTimer
      ) {
        return;
      }

      robotControl.polling = true;
      try {
        const response = await fetch(
          `/api/robot-command?t=${Date.now()}`,
          {
            cache: 'no-store'
          }
        );
        const reply = await response.json();
        applyCommandReply(reply, 'status');
      } catch {
        robotControl.connected = false;
        updateCommandControls();
      } finally {
        robotControl.polling = false;
      }
    }

    function keyboardVector() {
      let x = 0;
      let y = 0;
      let yaw = 0;

      if (
        robotControl.keys.has('w') ||
        robotControl.keys.has('arrowup')
      ) {
        x += 1;
      }
      if (
        robotControl.keys.has('s') ||
        robotControl.keys.has('arrowdown')
      ) {
        x -= 1;
      }
      if (
        robotControl.keys.has('a') ||
        robotControl.keys.has('arrowleft')
      ) {
        y += 1;
      }
      if (
        robotControl.keys.has('d') ||
        robotControl.keys.has('arrowright')
      ) {
        y -= 1;
      }
      if (robotControl.keys.has('q')) {
        yaw += 1;
      }
      if (robotControl.keys.has('e')) {
        yaw -= 1;
      }

      const magnitude = Math.hypot(x, y);
      if (magnitude > 1) {
        x /= magnitude;
        y /= magnitude;
      }

      return { x, y, yaw };
    }

    const MOTION_RAMP_START = 0.30;
    const MOTION_RAMP_MAX = 0.80;
    const MOTION_RAMP_STEP = 0.10;
    const MOTION_RAMP_INTERVAL_MS = 200;

    function currentMotionVector() {
      return robotControl.pointerVector || keyboardVector();
    }

    function currentRampSpeed() {
      if (!robotControl.motionStartedAt) {
        return MOTION_RAMP_START;
      }

      const elapsed = Math.max(0, performance.now() - robotControl.motionStartedAt);
      const completedSteps = Math.floor(elapsed / MOTION_RAMP_INTERVAL_MS);
      return Math.min(
        MOTION_RAMP_MAX,
        MOTION_RAMP_START + completedSteps * MOTION_RAMP_STEP
      );
    }

    function vectorIsZero(vector) {
      return (
        Math.abs(vector.x) < 1e-5 &&
        Math.abs(vector.y) < 1e-5 &&
        Math.abs(vector.yaw) < 1e-5
      );
    }

    async function sendCurrentMotion() {
      if (
        !robotControl.armed ||
        !robotControl.walkEnabled ||
        !robotControl.velocityEnabled ||
        !movementFsmAllowed()
      ) {
        stopMotionLoop(false);
        return;
      }

      const vector = currentMotionVector();

      if (vectorIsZero(vector)) {
        stopMotionLoop(true);
        return;
      }

      const speed = currentRampSpeed();
      const normalizedScale = speed / MOTION_RAMP_MAX;
      robotControl.rampSpeed = speed;

      await sendRobotCommand(
        'velocity',
        {
          x: vector.x * normalizedScale,
          y: vector.y * normalizedScale,
          yaw: vector.yaw * normalizedScale
        },
        { silent: true }
      );

      $('movementAvailability').textContent =
        `Chůze aktivní: ${speed.toFixed(1)} / ${MOTION_RAMP_MAX.toFixed(1)}. ` +
        'Po puštění se rychlost okamžitě vynuluje.';
    }

    function ensureMotionLoop() {
      if (
        !robotControl.armed ||
        !robotControl.walkEnabled ||
        !robotControl.velocityEnabled ||
        !movementFsmAllowed()
      ) {
        return;
      }

      if (!robotControl.motionTimer) {
        robotControl.motionStartedAt = performance.now();
        robotControl.rampSpeed = MOTION_RAMP_START;
        sendCurrentMotion();
        robotControl.motionTimer = setInterval(
          sendCurrentMotion,
          110
        );
      }
    }

    function stopMotionLoop(sendStop = true) {
      if (robotControl.motionTimer) {
        clearInterval(robotControl.motionTimer);
        robotControl.motionTimer = null;
      }

      robotControl.pointerVector = null;
      robotControl.keys.clear();
      robotControl.motionStartedAt = 0;
      robotControl.rampSpeed = 0.0;

      if (sendStop && robotControl.connected) {
        sendRobotCommand('stop', {}, { silent: false });
      }
    }

    async function emergencyDamp() {
      stopMotionLoop(false);
      const reply = await sendRobotCommand('damp');
      applyCommandReply(reply, 'damp');
    }

    async function emergencyStop() {
      stopMotionLoop(false);
      const reply = await sendRobotCommand('walk_disable');
      applyCommandReply(reply, 'walk_disable');
    }

    function installRobotControl() {
      setControlPanelVisible(true);
      updateCommandControls();

      $('locomotionToggle').addEventListener('click', () => {
        setExternalPanelVisible(false);
        $('armRawPanel').hidden = true;
        setControlPanelVisible($('robotControlPanel').hidden);
      });

      $('controlClose').addEventListener(
        'click',
        () => setControlPanelVisible(false)
      );

      $('emergencyDamp').addEventListener(
        'click',
        emergencyDamp
      );

      $('emergencyStop').addEventListener(
        'click',
        emergencyStop
      );

      $('armControl').addEventListener(
        'click',
        async () => {
          if (robotControl.armed) {
            stopMotionLoop(false);
            await sendRobotCommand('disarm');
            return;
          }

          const accepted = window.confirm(
            'Povolit vzdálené ovládání režimů robota?\n\n' +
            'Zkontroluj volný prostor, nouzový ovladač a stabilní Wi‑Fi.'
          );

          if (accepted) {
            await sendRobotCommand(
              'arm',
              { confirm: 'ARM' }
            );
          }
        }
      );

      for (
        const button of document.querySelectorAll(
          '[data-command]'
        )
      ) {
        button.addEventListener(
          'click',
          async () => {
            const action = button.dataset.command;
            if (action === 'stop') {
              await emergencyStop();
            } else if (action === 'damp') {
              await emergencyDamp();
            } else if (action === 'regular_mode') {
              stopMotionLoop(true);
              const accepted = window.confirm(
                'Přejít z Locked standing do Regular mode (výchozí FSM 501)?\n\n' +
                'Robot musí být jištěný. Raw ruce se před přechodem vypnou.'
              );
              if (accepted) {
                await sendRobotCommand('regular_mode');
              }
            } else if (action === 'running_mode') {
              stopMotionLoop(true);
              const accepted = window.confirm(
                'Přejít z Locked standing do Running mode (FSM 802)?\n\n' +
                'Robot musí stát na rovné neklouzavé podlaze. Ovladač měj připravený na Damping.'
              );
              if (accepted) {
                await sendRobotCommand('running_mode');
              }
            } else {
              stopMotionLoop(true);
              await sendRobotCommand(action);
            }
          }
        );
      }

      $('walkControl').addEventListener(
        'click',
        async () => {
          stopMotionLoop(false);

          if (robotControl.walkEnabled) {
            await sendRobotCommand('walk_disable');
            return;
          }

          const confirmation = window.prompt(
            'Povolení chůze aktivuje SetVelocity v Regular FSM 501 nebo Running FSM 802.\n' +
            'Robot musí stát na rovné neklouzavé podlaze a být jištěný.\n' +
            'Pro potvrzení napiš přesně: WALK'
          );

          if (confirmation === 'WALK') {
            await sendRobotCommand(
              'walk_enable',
              { confirm: 'WALK' }
            );
          }
        }
      );

      $('zeroTorqueButton').addEventListener(
        'click',
        async () => {
          const confirmation = window.prompt(
            'ZERO TORQUE může způsobit okamžitý pád robota.\n' +
            'Pro potvrzení napiš přesně: ZERO TORQUE'
          );

          if (confirmation === 'ZERO TORQUE') {
            stopMotionLoop(false);
            await sendRobotCommand(
              'zero_torque',
              { confirm: 'ZERO_TORQUE' }
            );
          }
        }
      );

      for (
        const button of document.querySelectorAll(
          '[data-speed-tier]'
        )
      ) {
        button.addEventListener(
          'click',
          () => sendRobotCommand(
            'set_speed_tier',
            { tier: button.dataset.speedTier }
          )
        );
      }

      for (
        const button of document.querySelectorAll(
          '[data-motion-x], [data-motion-y], [data-motion-yaw]'
        )
      ) {
        const release = event => {
          event.preventDefault();
          button.classList.remove('active');
          robotControl.pointerVector = null;
          stopMotionLoop(true);
        };

        button.addEventListener(
          'pointerdown',
          event => {
            event.preventDefault();
            if (
              !robotControl.armed ||
              !robotControl.walkEnabled ||
              !robotControl.velocityEnabled ||
              !movementFsmAllowed()
            ) {
              return;
            }

            button.setPointerCapture(event.pointerId);
            button.classList.add('active');
            robotControl.pointerVector = {
              x: Number(button.dataset.motionX || 0),
              y: Number(button.dataset.motionY || 0),
              yaw: Number(button.dataset.motionYaw || 0)
            };
            ensureMotionLoop();
          }
        );

        button.addEventListener('pointerup', release);
        button.addEventListener('pointercancel', release);
        button.addEventListener(
          'lostpointercapture',
          () => {
            button.classList.remove('active');
            robotControl.pointerVector = null;
            stopMotionLoop(true);
          }
        );
      }

      addEventListener(
        'keydown',
        event => {
          const target = event.target;
          if (
            target instanceof HTMLInputElement ||
            target instanceof HTMLTextAreaElement ||
            target instanceof HTMLSelectElement
          ) {
            return;
          }

          const key = event.key.toLowerCase();

          if (key === ' ') {
            event.preventDefault();
            emergencyStop();
            return;
          }

          const motionKeys = new Set([
            'w', 'a', 's', 'd', 'q', 'e',
            'arrowup', 'arrowdown',
            'arrowleft', 'arrowright'
          ]);

          if (!motionKeys.has(key)) {
            return;
          }

          event.preventDefault();

          if (
            !robotControl.armed ||
            !robotControl.walkEnabled ||
            !robotControl.velocityEnabled ||
            !movementFsmAllowed()
          ) {
            return;
          }

          robotControl.keys.add(key);
          ensureMotionLoop();
        }
      );

      addEventListener(
        'keyup',
        event => {
          const key = event.key.toLowerCase();
          if (robotControl.keys.delete(key)) {
            event.preventDefault();
            if (vectorIsZero(keyboardVector())) {
              stopMotionLoop(true);
            }
          }
        }
      );

      addEventListener(
        'blur',
        () => stopMotionLoop(true)
      );

      document.addEventListener(
        'visibilitychange',
        () => {
          if (document.hidden) {
            stopMotionLoop(true);
          }
        }
      );

      refreshRobotCommandStatus();
      setInterval(
        refreshRobotCommandStatus,
        1800
      );
    }


const ARM_RAW_JOINTS = [
      ['Levá ruka', 'left_shoulder_pitch', 'left_shoulder_pitch_joint'],
      ['Levá ruka', 'left_shoulder_roll', 'left_shoulder_roll_joint'],
      ['Levá ruka', 'left_shoulder_yaw', 'left_shoulder_yaw_joint'],
      ['Levá ruka', 'left_elbow', 'left_elbow_joint'],
      ['Levá ruka', 'left_wrist_roll', 'left_wrist_roll_joint'],
      ['Levá ruka', 'left_wrist_pitch', 'left_wrist_pitch_joint'],
      ['Levá ruka', 'left_wrist_yaw', 'left_wrist_yaw_joint'],
      ['Pravá ruka', 'right_shoulder_pitch', 'right_shoulder_pitch_joint'],
      ['Pravá ruka', 'right_shoulder_roll', 'right_shoulder_roll_joint'],
      ['Pravá ruka', 'right_shoulder_yaw', 'right_shoulder_yaw_joint'],
      ['Pravá ruka', 'right_elbow', 'right_elbow_joint'],
      ['Pravá ruka', 'right_wrist_roll', 'right_wrist_roll_joint'],
      ['Pravá ruka', 'right_wrist_pitch', 'right_wrist_pitch_joint'],
      ['Pravá ruka', 'right_wrist_yaw', 'right_wrist_yaw_joint']
    ];
    const armSliderByKey = new Map();
    let ghostRobot = null;
    let latestJointValues = {};

    // IK coordinate systems in the Three.js scene. The larger axes show the
    // requested target pose; the smaller axes show the pose actually reached
    // by the numerical IK solution.
    let ikMarkerFrame = null;
    const ikTargetAxes = {left: null, right: null};
    const ikSolvedAxes = {left: null, right: null};

    function updateArmRawStatus() {
      if (!$('armRawLink')) return;
      $('armRawLink').textContent = robotControl.armRawEnabled ? 'ENABLED' : 'DISABLED';
      $('armRawLink').className = robotControl.armRawEnabled ? 'ok' : 'bad';
      $('armRawWeight').textContent = robotControl.armRawWeight.toFixed(2);

      $('armPanelWalkState').textContent =
        robotControl.walkEnabled ? 'ENABLED' : 'DISABLED';
      $('armPanelWalkState').className =
        robotControl.walkEnabled ? 'ok' : 'bad';

      $('armWaistOwner').textContent =
        robotControl.walkEnabled
          ? 'LOCOMOTION'
          : 'ARM SDK HOLD';
      $('armWaistOwner').className =
        robotControl.walkEnabled ? 'ok' : '';

      $('armPanelWalk').textContent =
        robotControl.walkEnabled
          ? 'DISABLE WALK'
          : 'ENABLE WALK';
      $('armPanelWalk').disabled =
        !robotControl.armed || !movementFsmAllowed();

      $('armRawMode').textContent = robotControl.armRawLive ? 'LIVE' : 'PREVIEW';
      $('armControlKind').textContent = robotControl.armMode.toUpperCase();
      $('armRawProceed').disabled = !robotControl.armed || !robotControl.armRawEnabled;
      $('armRawLive').disabled = !robotControl.armed || !robotControl.armRawEnabled;
      $('armRawEnable').textContent = robotControl.armRawEnabled
        ? 'DISABLE ARMS' : 'ENABLE ARMS';
      $('armRawLive').textContent = robotControl.armRawLive ? 'LIVE: ON' : 'LIVE: OFF';
      $('armRawLive').classList.toggle('selected', robotControl.armRawLive);
    }

    function setArmPanelVisible(visible) {
      $('armRawPanel').hidden = !visible;
      $('armRawToggle').classList.toggle('selected', visible);
      if (visible) setControlPanelVisible(false);
      setIkMarkersVisible(visible && robotControl.armMode === 'ik');
    }

    function armTargetFromSliders() {
      const targets = {};
      for (const [key, slider] of armSliderByKey) targets[key] = Number(slider.value);
      return targets;
    }

    function updateCollisionUi(collision) {
      robotControl.lastCollision = collision || null;
      if (!collision || collision.available === false) {
        $('armCollisionStatus').textContent = robotControl.collisionAvailable ? 'READY' : 'UNAVAILABLE';
        $('armCollisionStatus').className = robotControl.collisionAvailable ? 'ok' : 'bad';
        $('armCollisionDistance').textContent = '—';
        return;
      }

      const info = collision.result || collision.requested || collision;
      const distance = Number(info.minimum_distance_m);
      const limited = Boolean(collision.limited);
      const accepted = collision.accepted !== false;
      $('armCollisionStatus').textContent = limited
        ? 'LIMITED'
        : (accepted ? 'SAFE' : 'BLOCKED');
      $('armCollisionStatus').className = (!accepted || limited) ? 'warn' : 'ok';
      $('armCollisionDistance').textContent = Number.isFinite(distance)
        ? `${(distance * 1000).toFixed(1)} mm`
        : '—';

      if (limited && collision.message) {
        $('armRawLast').textContent = collision.message;
      }
    }

    async function checkCollisionTargets(targets) {
      if (!robotControl.collisionAvailable) {
        return {ok: true, targets, collision: {available: false}};
      }
      const response = await fetch('/api/arm-collision/check', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        cache: 'no-store',
        body: JSON.stringify({targets})
      });
      return response.json();
    }

    async function previewRawWithCollision() {
      if (robotControl.collisionPending || robotControl.armMode !== 'raw') return;
      robotControl.collisionPending = true;
      try {
        const reply = await checkCollisionTargets(armTargetFromSliders());
        if (reply.targets) {
          robotControl.rawSafeTargets = reply.targets;
          applyGhostTargetMap(reply.targets);
        }
        updateCollisionUi(reply.collision);
        if (robotControl.armRawLive && reply.ok !== false) {
          await sendArmTargets();
        }
      } catch (error) {
        $('armRawLast').textContent = `collision preview: ${error}`;
      } finally {
        robotControl.collisionPending = false;
      }
    }

    function scheduleRawCollisionPreview() {
      clearTimeout(robotControl.collisionTimer);
      robotControl.collisionTimer = setTimeout(previewRawWithCollision, 80);
    }

    function applyGhostTargetMap(targets) {
      if (!ghostRobot || !targets) return;
      for (const [, key, jointName] of ARM_RAW_JOINTS) {
        if (Number.isFinite(Number(targets[key]))) {
          ghostRobot.setJointValue(jointName, Number(targets[key]));
        }
      }
    }

    function applyGhostTargets() {
      if (robotControl.armMode === 'ik') {
        applyGhostTargetMap(robotControl.ikSolutions.left);
        applyGhostTargetMap(robotControl.ikSolutions.right);
        return;
      }
      const targets = robotControl.rawSafeTargets || armTargetFromSliders();
      applyGhostTargetMap(targets);
    }

    async function sendArmTargets() {
      if (!robotControl.armRawEnabled) return;
      let targets;
      if (robotControl.armMode === 'ik') {
        targets = {
          ...(robotControl.ikSolutions.left || {}),
          ...(robotControl.ikSolutions.right || {})
        };
        if (!Object.keys(targets).length) {
          $('armRawLast').textContent = 'nejdřív vypočti IK preview';
          return;
        }
      } else {
        const checked = await checkCollisionTargets(armTargetFromSliders());
        targets = checked.targets || armTargetFromSliders();
        robotControl.rawSafeTargets = targets;
        applyGhostTargetMap(targets);
        updateCollisionUi(checked.collision);
        if (checked.ok === false) {
          $('armRawLast').textContent = checked.collision?.message || 'self-collision blocked';
          return;
        }
      }
      const reply = await sendRobotCommand('arm_raw_set_targets', {targets});
      if (reply?.safe_targets) {
        if (robotControl.armMode === 'raw') robotControl.rawSafeTargets = reply.safe_targets;
        applyGhostTargetMap(reply.safe_targets);
      }
      if (reply?.collision) updateCollisionUi(reply.collision);
      $('armRawLast').textContent = reply?.ok ? 'target accepted' : (reply?.error || 'error');
    }

    function scheduleLiveArmSend() {
      clearTimeout(robotControl.armRawSendTimer);
      if (robotControl.armMode === 'ik') {
        robotControl.armRawSendTimer = setTimeout(
          () => previewIk(true), 100
        );
      } else {
        scheduleRawCollisionPreview();
      }
    }

    function buildArmControls() {
      const host = $('armJointControls');
      host.innerHTML = '';
      let group = '';
      for (const [groupName, key, jointName] of ARM_RAW_JOINTS) {
        if (groupName !== group) {
          group = groupName;
          const section = document.createElement('div');
          section.className = 'armJointGroup';
          section.innerHTML = `<h3>${groupName}</h3>`;
          host.append(section);
        }
        const joint = robot?.joints?.[jointName];
        let min = Number(joint?.limit?.lower);
        let max = Number(joint?.limit?.upper);
        if (!Number.isFinite(min)) min = -2.8;
        if (!Number.isFinite(max)) max = 2.8;
        const row = document.createElement('label');
        row.className = 'armJointRow';
        const label = document.createElement('span');
        label.textContent = key.replaceAll('_', ' ');
        const slider = document.createElement('input');
        slider.type = 'range'; slider.min = min; slider.max = max; slider.step = '0.01';
        slider.value = robotControl.armRawActual[key] ?? latestJointValues[jointName] ?? 0;
        const value = document.createElement('span');
        value.className = 'armJointValue'; value.textContent = `${Number(slider.value).toFixed(2)} rad`;
        slider.addEventListener('input', () => {
          value.textContent = `${Number(slider.value).toFixed(2)} rad`;
          robotControl.rawSafeTargets = null;
          scheduleRawCollisionPreview();
        });
        armSliderByKey.set(key, slider);
        row.append(label, slider, value);
        host.lastElementChild.append(row);
      }
      applyGhostTargets();
    }

    function copyActualToArmPreview() {
      robotControl.rawSafeTargets = null;
      for (const [, key, jointName] of ARM_RAW_JOINTS) {
        const slider = armSliderByKey.get(key);
        const value = robotControl.armRawActual[key] ?? latestJointValues[jointName];
        if (slider && Number.isFinite(Number(value))) {
          slider.value = Number(value);
          slider.dispatchEvent(new Event('input'));
        }
      }
    }

    /*
     * IK GUI WORKSPACE LIMITS
     * -----------------------
     * These values control only the slider/number-input ranges in the GUI.
     * They do not change the physical joint limits from the URDF. Adjust this
     * object when you want a larger or smaller Cartesian workspace.
     */
    const IK_GUI_LIMITS = {
      x:     {min: -1.20, max: 1.20, step: 0.005, unit: 'm'},
      y:     {min: -1.20, max: 1.20, step: 0.005, unit: 'm'},
      z:     {min: -0.80, max: 2.00, step: 0.005, unit: 'm'},
      roll:  {min: -Math.PI, max: Math.PI, step: 0.01, unit: 'rad'},
      pitch: {min: -Math.PI, max: Math.PI, step: 0.01, unit: 'rad'},
      yaw:   {min: -Math.PI, max: Math.PI, step: 0.01, unit: 'rad'}
    };

    const IK_FIELDS = Object.entries(IK_GUI_LIMITS).map(
      ([name, limit]) => [
        name, limit.min, limit.max, limit.step, limit.unit
      ]
    );
    const ikInputs = {left: new Map(), right: new Map()};

    function setIkMarkerPose(marker, pose) {
      if (!marker || !pose) return;
      const position = pose.position || [];
      const rpy = pose.rpy || [];
      if (position.length !== 3 || rpy.length !== 3) return;

      marker.position.set(
        Number(position[0]),
        Number(position[1]),
        Number(position[2])
      );

      // Pinocchio rpyToMatrix uses Rz(yaw) * Ry(pitch) * Rx(roll).
      marker.quaternion.setFromEuler(
        new THREE.Euler(
          Number(rpy[0]),
          Number(rpy[1]),
          Number(rpy[2]),
          'ZYX'
        )
      );
    }

    function updateIkTargetMarker(side) {
      if (!ikTargetAxes[side] || !ikInputs[side]?.size) return;
      setIkMarkerPose(ikTargetAxes[side], ikTargetFromInputs(side));
    }

    function updateIkSolvedMarker(side, pose) {
      setIkMarkerPose(ikSolvedAxes[side], pose);
    }

    function setIkMarkersVisible(visible) {
      if (ikMarkerFrame) ikMarkerFrame.visible = Boolean(visible);
    }

    function buildIkInputs(side) {
      const host = $(`${side}IkInputs`);
      host.innerHTML = '';
      for (const [name, min, max, step, unit] of IK_FIELDS) {
        const row = document.createElement('label'); row.className = 'ikInputRow';
        const title = document.createElement('span'); title.textContent = name.toUpperCase();
        const slider = document.createElement('input'); slider.type = 'range';
        slider.min = min; slider.max = max; slider.step = step; slider.value = 0;
        const number = document.createElement('input'); number.type = 'number';
        number.min = min; number.max = max; number.step = step; number.value = 0;
        const update = value => {
          const clipped = Math.max(min, Math.min(max, Number(value)));
          slider.value = clipped; number.value = clipped.toFixed(name.length === 1 ? 3 : 2);
          updateIkTargetMarker(side);
          scheduleIkPreview();
        };
        slider.addEventListener('input', () => update(slider.value));
        number.addEventListener('change', () => update(number.value));
        number.title = unit;
        ikInputs[side].set(name, {slider, number});
        row.append(title, slider, number); host.append(row);
      }
    }

    function ikTargetFromInputs(side) {
      const get = name => Number(ikInputs[side].get(name).number.value);
      return {position: [get('x'), get('y'), get('z')], rpy: [get('roll'), get('pitch'), get('yaw')]};
    }

    function setIkInputs(side, pose) {
      if (!pose) return;
      const values = [...pose.position, ...pose.rpy];
      IK_FIELDS.forEach(([name, min, max], i) => {
        const value = Math.max(min, Math.min(max, Number(values[i])));
        const pair = ikInputs[side].get(name);
        pair.slider.value = value; pair.number.value = value.toFixed(name.length === 1 ? 3 : 2);
      });
      robotControl.ikTargets[side] = pose;
      updateIkTargetMarker(side);
    }

    async function loadCurrentIkPoses() {
      try {
        const reply = await fetch(`/api/arm-ik/current?t=${Date.now()}`, {cache:'no-store'}).then(r => r.json());
        if (!reply.ok) throw new Error(reply.error || 'IK current pose failed');
        setIkInputs('left', reply.left); setIkInputs('right', reply.right);
        updateIkSolvedMarker('left', reply.left);
        updateIkSolvedMarker('right', reply.right);
        $('armIkStatus').textContent = 'READY'; $('armIkStatus').className = 'ok';
        robotControl.ikAvailable = true;
        await previewIk(false);
      } catch (error) {
        $('armIkStatus').textContent = 'ERROR'; $('armIkStatus').className = 'bad';
        $('armRawLast').textContent = String(error);
        robotControl.ikAvailable = false;
      }
    }

    async function refreshIkEeMarkers() {
      if (
        robotControl.armMode !== 'ik' ||
        $('armRawPanel').hidden ||
        !robotControl.ikAvailable
      ) return;

      try {
        const reply = await fetch(
          `/api/arm-ik/current?t=${Date.now()}`,
          {cache: 'no-store'}
        ).then(response => response.json());
        if (!reply.ok) return;
        updateIkSolvedMarker('left', reply.left);
        updateIkSolvedMarker('right', reply.right);
      } catch {
        // Status text and the next polling cycle handle temporary outages.
      }
    }

    async function previewIk(sendLive = false) {
      if (robotControl.ikPreviewPending || !robotControl.ikAvailable) return;
      robotControl.ikPreviewPending = true;
      try {
        for (const side of ['left', 'right']) {
          const response = await fetch('/api/arm-ik/preview', {
            method:'POST', headers:{'Content-Type':'application/json'}, cache:'no-store',
            body: JSON.stringify({
              side, target: ikTargetFromInputs(side),
              position_only: $(`${side}IkPositionOnly`).checked
            })
          });
          const reply = await response.json();
          const metrics = $(`${side}IkMetrics`);
          const limitedText = reply.collision_limited ? ' · SELF-COLLISION LIMIT' : '';
          metrics.textContent = reply.ok
            ? `OK · poloha ${Number(reply.position_error_m).toFixed(4)} m · orientace ${Number(reply.rotation_error_rad).toFixed(3)} rad · ${reply.iterations} iterací${limitedText}`
            : `CHYBA: ${reply.error || 'solver nekonvergoval'}`;
          metrics.className = `ikMetrics ${(reply.ok && !reply.collision_limited) ? '' : 'warn'}`;
          if (reply.collision) updateCollisionUi(reply.collision);
          if (reply.ok) robotControl.ikSolutions[side] = reply.targets;
        }
        applyGhostTargets();
        if (sendLive && robotControl.armRawLive) await sendArmTargets();
      } catch (error) {
        $('armRawLast').textContent = `IK preview: ${error}`;
      } finally {
        robotControl.ikPreviewPending = false;
      }
    }

    function scheduleIkPreview() {
      if (robotControl.armMode !== 'ik') return;
      clearTimeout(robotControl.ikPreviewTimer);
      robotControl.ikPreviewTimer = setTimeout(
        () => previewIk(robotControl.armRawLive), 120
      );
    }

    function setArmControlMode(mode) {
      robotControl.armMode = mode;
      $('armRawControls').hidden = mode !== 'raw';
      $('armIkControls').hidden = mode !== 'ik';
      $('armModeRaw').classList.toggle('selected', mode === 'raw');
      $('armModeIk').classList.toggle('selected', mode === 'ik');
      updateArmRawStatus();
      setIkMarkersVisible(mode === 'ik' && !$('armRawPanel').hidden);
      if (mode === 'raw') {
        copyActualToArmPreview();
        scheduleRawCollisionPreview();
      } else {
        loadCurrentIkPoses();
      }
    }

    function installArmRawControl() {
      $('armRawToggle').addEventListener('click', () => {
        setExternalPanelVisible(false);
        setArmPanelVisible($('armRawPanel').hidden);
      });
      $('armModeRaw').addEventListener('click', () => setArmControlMode('raw'));
      $('armModeIk').addEventListener('click', () => setArmControlMode('ik'));
      $('armIkCopyActual').addEventListener('click', loadCurrentIkPoses);
      $('leftIkPositionOnly').addEventListener('change', scheduleIkPreview);
      $('rightIkPositionOnly').addEventListener('change', scheduleIkPreview);
      $('armPanelWalk').addEventListener(
        'click',
        async () => {
          stopMotionLoop(false);

          if (robotControl.walkEnabled) {
            await sendRobotCommand('walk_disable');
            updateArmRawStatus();
            return;
          }

          if (!robotControl.armed) {
            alert('Nejdřív aktivuj ARM v panelu Locomotion.');
            return;
          }

          if (!movementFsmAllowed()) {
            alert(
              'Chůze je možná pouze v Regular FSM 501 ' +
              'nebo Running FSM 802.'
            );
            return;
          }

          const confirmation = window.prompt(
            'Povolit chůzi současně s ovládáním rukou?\n\n' +
            'Locomotion bude řídit nohy a pas. ' +
            'rt/arm_sdk bude řídit pouze ruce.\n\n' +
            'Pro potvrzení napiš přesně: WALK'
          );

          if (confirmation === 'WALK') {
            await sendRobotCommand(
              'walk_enable',
              { confirm: 'WALK' }
            );
            updateArmRawStatus();
          }
        }
      );

      $('armRawClose').addEventListener('click', () => setArmPanelVisible(false));
      $('armRawCopyActual').addEventListener('click', copyActualToArmPreview);
      $('armRawProceed').addEventListener('click', sendArmTargets);
      $('armRawLive').addEventListener('click', () => {
        robotControl.armRawLive = !robotControl.armRawLive;
        updateArmRawStatus();
        if (robotControl.armRawLive) {
          if (robotControl.armMode === 'ik') previewIk(true); else sendArmTargets();
        }
      });
      $('armRawEnable').addEventListener('click', async () => {
        if (!robotControl.armed) {
          alert('Nejdřív aktivuj ARM v panelu Locomotion. ARM pouze povolí vzdálené příkazy; nemění FSM.');
          return;
        }
        if (robotControl.armRawEnabled) {
          robotControl.armRawLive = false;
          await sendRobotCommand('arm_raw_disable');
          updateArmRawStatus();
          return;
        }
        const ok = confirm(
          'Povolit řízení rukou přes rt/arm_sdk?\n\n' +
          'Ruce mohou zůstat aktivní během chůze. ' +
          'Při aktivní chůzi zůstává pas pod locomotion controllerem.\n\n' +
          'Robot musí být jištěný a prostor kolem rukou volný.'
        );
        if (ok) {
          await sendRobotCommand('arm_raw_enable', {confirm: 'RAW_ARMS'});
          copyActualToArmPreview();
        }
      });
      updateArmRawStatus();
    }

    function showError(message) {
      $('error').textContent = message;
      $('error').style.display = 'block';
    }

    function quaternionFromRpy({ roll, pitch, yaw }) {
      return new THREE.Quaternion().setFromEuler(
        new THREE.Euler(roll, pitch, yaw, 'XYZ')
      );
    }

    function applyFrameTransform(group, translation, rotationRpy) {
      group.position.set(
        translation.x,
        translation.y,
        translation.z
      );

      group.quaternion.copy(
        quaternionFromRpy(rotationRpy)
      );
    }

    function updateTelemetry(packet) {
      const battery = packet.battery || {};

      $('batterySoc').textContent =
        Number.isFinite(Number(battery.soc_percent))
          ? `${Number(battery.soc_percent).toFixed(0)} % (SOH ${fmt(battery.soh_percent, 0, '%')})`
          : '—';

      $('batteryPower').textContent =
        `${fmt(battery.voltage_v, 2, ' V')} / ${fmt(battery.current_a, 2, ' A')}`;

      $('batteryWatts').textContent =
        fmt(battery.power_w, 1, ' W');

      $('cells').textContent =
        `${fmt(battery.cell_min_v, 3)} / ` +
        `${fmt(battery.cell_max_v, 3)} / ` +
        `${fmt(battery.cell_delta_v, 3, ' V')}`;

      $('bmsTemp').textContent =
        `${fmt(battery.temperature_min_c, 0)}–` +
        `${fmt(battery.temperature_max_c, 0, ' °C')}`;

      const maxMotorTemperature =
        packet.health?.max_motor_temperature_c;

      $('motorTemp').textContent =
        fmt(maxMotorTemperature, 1, ' °C');

      $('motorTemp').className =
        `value ${
          Number(maxMotorTemperature) >= 75
            ? 'bad'
            : Number(maxMotorTemperature) >= 60
              ? 'warn'
              : ''
        }`;

      $('mainboardTemp').textContent =
        fmt(packet.health?.mainboard_temperature_c, 1, ' °C');

      const motion = packet.motion || packet.sport || {};
      const textStates = packet.state_strings || {};
      const textSummary =
        Object.values(textStates).filter(Boolean).join(' | ');

      $('operatingMode').textContent =
        packet.operating_mode_hint ||
        textSummary ||
        'nezjištěno';

      $('sportMode').textContent =
        SPORT_MODES[motion.mode] ??
        motion.mode ??
        '—';

      $('gait').textContent =
        GAITS[motion.gait_type] ??
        motion.gait_type ??
        '—';

      const velocity = motion.velocity_mps;

      const speed =
        Array.isArray(velocity) && velocity.length >= 2
          ? Math.hypot(
              Number(velocity[0]) || 0,
              Number(velocity[1]) || 0
            )
          : NaN;

      $('velocity').textContent =
        fmt(speed, 2, ' m/s');

      $('bodyHeight').textContent =
        fmt(motion.body_height_m, 3, ' m');

      const errorCode = motion.error_code;

      $('errorCode').textContent =
        errorCode ?? '—';

      $('errorCode').className =
        `value ${Number(errorCode) ? 'bad' : ''}`;

      const motorErrors =
        packet.health?.motors_with_error_state || [];

      $('lostMotors').textContent =
        motorErrors.length
          ? motorErrors.join(', ')
          : '0';

      $('lostMotors').className =
        `value ${motorErrors.length ? 'bad' : ''}`;

      $('motorModes').textContent =
        Object.entries(packet.motor_mode_counts || {})
          .map(([mode, count]) => `${mode}:${count}`)
          .join('  ') || '—';

      $('machineMode').textContent =
        `${packet.robot?.mode_machine ?? '—'} / ` +
        `${packet.robot?.mode_pr ?? '—'}`;

      const ages =
        Object.values(packet.source_age_s || {})
          .filter(Number.isFinite)
          .filter(value => value < 10);

      $('dataAge').textContent =
        ages.length
          ? `${(Math.max(...ages) * 1000).toFixed(0)} ms`
          : '—';

      $('rawTelemetry').textContent = JSON.stringify(
        {
          robot: packet.robot,
          operating_mode_hint: packet.operating_mode_hint,
          state_strings: packet.state_strings,
          battery: packet.battery,
          motion: packet.motion,
          emergency_stop: packet.emergency_stop,
          health: packet.health,
          motor_mode_counts: packet.motor_mode_counts,
          mainboard: packet.mainboard,
          remote: packet.remote,
          source_age_s: packet.source_age_s
        },
        null,
        2
      );
    }


/*
 * External policy / trajectory lease UI.
 */
const externalControl = {
  sessionId: null,
  enabled: false,
  polling: false
};

function setExternalPanelVisible(visible) {
  $('externalPanel').hidden = !visible;
  $('externalToggle').classList.toggle('selected', visible);
}

function renderExternalStatus(status) {
  externalControl.enabled = Boolean(status.enabled);
  $('externalState').textContent = status.enabled ? 'ENABLED' : 'DISABLED';
  $('externalState').className = status.enabled ? 'ok' : 'bad';
  $('externalModeState').textContent = status.mode || '—';
  $('externalHeartbeat').textContent = Number.isFinite(status.heartbeat_age_s)
    ? `${status.heartbeat_age_s.toFixed(2)} s`
    : '—';
  $('externalLast').textContent = status.last_error || status.last_command || '—';
  // Before a session is enabled the checkbox is a local configuration for
  // the next enable request. Do not overwrite that choice with the inactive
  // manager's previous/default value on every status poll.
  if (status.enabled) {
    $('externalCollision').checked = Boolean(status.self_collision);
  }
  $('externalEnable').textContent = status.enabled
    ? 'DISABLE EXTERNAL CONTROL'
    : 'ENABLE EXTERNAL CONTROL';
  $('externalMode').disabled = status.enabled;
  $('externalCollision').disabled = status.enabled && !externalControl.sessionId;
}

async function externalRequest(operation, body = {}) {
  const response = await fetch(`/api/external-control/${operation}`, {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify(body),
    cache: 'no-store'
  });
  const reply = await response.json();
  if (!reply.ok) throw new Error(reply.error || 'external control error');
  renderExternalStatus(reply);
  return reply;
}

async function refreshExternalStatus() {
  if (externalControl.polling) return;
  externalControl.polling = true;
  try {
    if (externalControl.sessionId) {
      await externalRequest('heartbeat', {
        session_id: externalControl.sessionId
      });
      return;
    }
    const response = await fetch('/api/external-control/status', {cache:'no-store'});
    renderExternalStatus(await response.json());
  } catch (error) {
    if (externalControl.sessionId) {
      externalControl.sessionId = null;
    }
    $('externalLast').textContent = String(error);
  } finally {
    externalControl.polling = false;
  }
}

function installExternalControl() {
  $('externalExample').textContent =
`from external_control_client import WalkingArms

with WalkingArms("http://SERVER:8080") as robot:
    robot.step(
        arms={"left_elbow": 1.0},
        velocity={"x": 0.2, "y": 0, "yaw": 0},
    )`;

  $('externalToggle').addEventListener('click', () => {
    const show = $('externalPanel').hidden;
    setExternalPanelVisible(show);
    if (show) {
      setControlPanelVisible(false);
      setArmPanelVisible(false);
    }
  });
  $('externalClose').addEventListener('click', () => setExternalPanelVisible(false));
  $('externalEnable').addEventListener('click', async () => {
    try {
      if (externalControl.enabled) {
        if (!externalControl.sessionId) {
          throw new Error('Session vlastní jiný klient; použij jeho token nebo nouzový STOP');
        }
        await externalRequest('disable', {session_id: externalControl.sessionId});
        externalControl.sessionId = null;
      } else {
        const reply = await externalRequest('enable', {
          mode: $('externalMode').value,
          self_collision: $('externalCollision').checked
        });
        externalControl.sessionId = reply.session_id;
      }
    } catch (error) {
      $('externalLast').textContent = String(error);
    }
  });
  $('externalCollision').addEventListener('change', async () => {
    if (!externalControl.sessionId) return;
    try {
      await externalRequest('configure', {
        session_id: externalControl.sessionId,
        self_collision: $('externalCollision').checked
      });
    } catch (error) {
      $('externalLast').textContent = String(error);
    }
  });
  refreshExternalStatus();
  // Background tabs may throttle timers to roughly one tick per second.
  // This remains comfortably below the server's 3 s lease timeout.
  setInterval(refreshExternalStatus, 500);
}


/*
     * ============================================================
     * THREE.JS SCÉNA
     * ============================================================
     */

    const host = document.querySelector('#scene');

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x0b0f14);
    scene.fog = new THREE.Fog(0x0b0f14, 5, 15);

    /*
     * Three.js standardně používá Y-up.
     * Pro ROS/URDF zde explicitně nastavujeme Z-up.
     */
    THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

    const camera = new THREE.PerspectiveCamera(
      42,
      innerWidth / innerHeight,
      0.01,
      100
    );

    camera.up.set(0, 0, 1);
    camera.position.set(2.4, 1.5, 1.3);

    const renderer = new THREE.WebGLRenderer({
      antialias: true
    });

    renderer.setPixelRatio(
      Math.min(devicePixelRatio, 2)
    );

    renderer.setSize(
      innerWidth,
      innerHeight
    );

    renderer.outputColorSpace =
      THREE.SRGBColorSpace;

    renderer.shadowMap.enabled = true;

    host.append(renderer.domElement);

    const controls = new OrbitControls(
      camera,
      renderer.domElement
    );

    controls.target.set(0, 0, 0.75);
    controls.enableDamping = true;

    scene.add(
      new THREE.HemisphereLight(
        0xbdd9ff,
        0x25303a,
        2.2
      )
    );

    const sun = new THREE.DirectionalLight(
      0xffffff,
      2.6
    );

    sun.position.set(2, -2, 4);
    scene.add(sun);

    /*
     * Grid leží v rovině XY, osa Z směřuje nahoru.
     */
    const grid = new THREE.GridHelper(
      10,
      40,
      0x314055,
      0x1c2633
    );

    grid.rotation.x = Math.PI / 2;
    scene.add(grid);

    /*
     * Společný světový rámec.
     */
    const worldFrame = new THREE.Group();
    worldFrame.name = 'worldFrame';
    scene.add(worldFrame);

    /*
     * Robot frame: sem se aplikuje IMU orientace.
     */
    const robotFrame = new THREE.Group();
    robotFrame.name = 'robotFrame';
    worldFrame.add(robotFrame);

    // Marker coordinates are expressed in the same URDF base frame as the IK
    // solver. The robot mesh itself is shifted by ROBOT_Z_OFFSET, therefore
    // the marker parent receives the same visual offset.
    ikMarkerFrame = new THREE.Group();
    ikMarkerFrame.name = 'ikMarkerFrame';
    ikMarkerFrame.position.set(0, 0, ROBOT_Z_OFFSET);
    ikMarkerFrame.visible = false;
    robotFrame.add(ikMarkerFrame);

    for (const side of ['left', 'right']) {
      const targetAxes = new THREE.AxesHelper(0.18);
      targetAxes.name = `${side}_ik_target_axes`;
      targetAxes.renderOrder = 20;
      targetAxes.traverse(object => {
        if (object.material) {
          object.material.depthTest = false;
          object.material.transparent = true;
          object.material.opacity = 1.0;
        }
      });
      ikMarkerFrame.add(targetAxes);
      ikTargetAxes[side] = targetAxes;

      const solvedAxes = new THREE.AxesHelper(0.10);
      solvedAxes.name = `${side}_ik_solved_axes`;
      solvedAxes.renderOrder = 19;
      solvedAxes.traverse(object => {
        if (object.material) {
          object.material.depthTest = false;
          object.material.transparent = true;
          object.material.opacity = 0.55;
        }
      });
      ikMarkerFrame.add(solvedAxes);
      ikSolvedAxes[side] = solvedAxes;
    }

    /*
     * LiDAR frame: pevná TF transformace vůči robotovi.
     */
    const lidarFrame = new THREE.Group();
    lidarFrame.name = 'livox_frame';
    robotFrame.add(lidarFrame);

    applyFrameTransform(
      lidarFrame,
      LIDAR_TRANSLATION,
      LIDAR_ROTATION_RPY
    );

    /*
     * RGB-D frame je připravený pro budoucí použití.
     */
    const rgbdFrame = new THREE.Group();
    rgbdFrame.name = 'rgbd_frame';
    robotFrame.add(rgbdFrame);

    applyFrameTransform(
      rgbdFrame,
      RGBD_TRANSLATION,
      RGBD_ROTATION_RPY
    );

    function makePointCloud(
      color,
      size,
      parent
    ) {
      const geometry =
        new THREE.BufferGeometry();

      const material =
        new THREE.PointsMaterial({
          color,
          size,
          sizeAttenuation: true
        });

      const points =
        new THREE.Points(
          geometry,
          material
        );

      points.visible = false;
      parent.add(points);

      return points;
    }
    lidarFrame.scale.set(1, -1, -1);
    const lidarPoints = makePointCloud(
      0x61dafb,
      0.018,
      lidarFrame
    );
    rgbdFrame.scale.set(-1, 1, -1);
    const rgbdPoints = makePointCloud(
      0xffb86c,
      0.012,
      rgbdFrame
    );

    /*
     * ============================================================
     * URDF ROBOT
     * ============================================================
     */

    let robot = null;

    const loader = new URDFLoader();
    loader.packages = '';

    loader.load(
      '/G1_urdf.urdf',

      model => {
        robot = model;

        /*
         * Posun URDF tak, aby chodidla přibližně ležela na gridu.
         * Pokud bude robot příliš vysoko/nízko, uprav ROBOT_Z_OFFSET.
         */
        robot.position.set(
          0,
          0,
          ROBOT_Z_OFFSET
        );

        robot.traverse(object => {
          if (object.isMesh) {
            object.castShadow = true;
            object.receiveShadow = true;
          }
        });

        robotFrame.add(robot);
        buildArmControls();

        const ghostLoader = new URDFLoader();
        ghostLoader.packages = '';
        ghostLoader.load('/G1_urdf_ghost.urdf', ghost => {
          ghostRobot = ghost;
          ghost.position.copy(robot.position);
          ghost.traverse(object => {
            if (object.isMesh) {
              object.material = object.material.clone();
              object.material.transparent = true;
              object.material.opacity = 0.22;
              object.material.depthWrite = false;
              object.castShadow = false;
            }
          });
          robotFrame.add(ghostRobot);
          for (const [jointName, value] of Object.entries(latestJointValues)) {
            ghostRobot.setJointValue(jointName, value);
          }
          applyGhostTargets();
        });
      },

      undefined,

      error => {
        showError(
          'URDF/mesh se nepodařilo načíst. ' +
          'Zkontroluj G1_urdf.urdf, složku meshes a internetové připojení. ' +
          error
        );
      }
    );


/*
     * ============================================================
     * ŘÍZENÍ STREAMŮ
     * ============================================================
     */

    async function setStreams() {
      const state = {
        lidar: $('streamLidar').checked,
        rgbd: $('streamRgbd').checked,
        camera: $('streamCamera').checked,
        d455_camera: $('streamD455Camera').checked
      };

      try {
        const response = await fetch(
          '/api/streams',
          {
            method: 'POST',
            headers: {
              'Content-Type': 'application/json'
            },
            body: JSON.stringify(state)
          }
        );

        const reply = await response.json();

        $('streamStatus').textContent =
          reply.error ||
          Object.entries(reply.streams || state)
            .filter(([, enabled]) => enabled)
            .map(([name]) => name)
            .join(' + ') ||
          'vypnuto';
      } catch {
        $('streamStatus').textContent =
          'chyba řízení';
      }

      $('cameraPanel').style.display =
        state.camera
          ? 'block'
          : 'none';

      $('d455CameraPanel').style.display =
        state.d455_camera
          ? 'block'
          : 'none';

      const d455Image = $('d455CameraImage');
      if (state.d455_camera) {
        if (!d455Image.src.endsWith('/camera/d455.mjpg')) {
          d455Image.src = '/camera/d455.mjpg';
        }
      } else {
        d455Image.removeAttribute('src');
      }

      lidarPoints.visible = state.lidar;
      rgbdPoints.visible = state.rgbd;
    }

    async function updatePointCloud(
      source,
      object
    ) {
      const checkbox =
        source === 'lidar'
          ? $('streamLidar')
          : $('streamRgbd');

      if (!checkbox.checked) {
        return;
      }

      try {
        const response = await fetch(
          `/pointcloud/${source}.bin?t=${Date.now()}`,
          {
            cache: 'no-store'
          }
        );

        if (!response.ok) {
          return;
        }

        const data =
          await response.arrayBuffer();

        const view =
          new DataView(data);

        const metaLength =
          view.getUint32(0, false);

        const decoder =
          new TextDecoder();

        const meta = JSON.parse(
          decoder.decode(
            new Uint8Array(
              data,
              4,
              metaLength
            )
          )
        );

        const xyzOffset =
          4 + metaLength;

        const xyz =
          new Float32Array(
            data.slice(xyzOffset)
          );

        object.geometry.setAttribute(
          'position',
          new THREE.BufferAttribute(
            xyz,
            3
          )
        );

        object.geometry.computeBoundingSphere();
        object.visible = true;

        object.userData.frameId =
          meta.frame_id || '';
      } catch {
        /*
         * Při čekání na první frame server vrací 404.
         * Není potřeba zobrazovat chybu uživateli.
         */
      }
    }


/*
     * ============================================================
     * TELEMETRIE
     * ============================================================
     */

    let packetCount = 0;
    let rateTime = performance.now();
    let lastPacket = 0;

    const imuCorrection =
      quaternionFromRpy(
        IMU_CORRECTION_RPY
      );

    const events =
      new EventSource('/events');

    events.onmessage = event => {
      let packet;

      try {
        packet =
          JSON.parse(event.data);
      } catch {
        return;
      }

      lastPacket =
        performance.now();

      packetCount++;

      $('dot').classList.add('live');
      $('status').textContent = 'živé';

      $('source').textContent =
        packet._web?.source ?? '—';

      $('motors').textContent =
        Array.isArray(packet.motors)
          ? packet.motors.length
          : '—';

      updateTelemetry(packet);

      const quaternion =
        packet.imu?.quaternion_wxyz;

      if (
        Array.isArray(quaternion) &&
        quaternion.length === 4
      ) {
        $('imu').textContent =
          quaternion
            .map(value =>
              Number(value).toFixed(2)
            )
            .join(' ');

        if ($('useImu').checked) {
          const imuQuaternion =
            new THREE.Quaternion(
              quaternion[1],
              quaternion[2],
              quaternion[3],
              quaternion[0]
            ).normalize();

          if (USE_IMU_CONJUGATE) {
            imuQuaternion.conjugate();
          }

          robotFrame.quaternion
            .copy(imuQuaternion)
            .multiply(imuCorrection)
            .normalize();
        } else {
          robotFrame.quaternion.identity();
        }
      }

      if (
        robot &&
        Array.isArray(packet.motors)
      ) {
        for (const motor of packet.motors) {
          const jointName =
            JOINTS[Number(motor.i)];

          if (
            jointName &&
            Number.isFinite(
              Number(motor.q)
            )
          ) {
            const q = Number(motor.q);
            latestJointValues[jointName] = q;
            robot.setJointValue(jointName, q);
            if (ghostRobot && !ARM_RAW_JOINTS.some(item => item[2] === jointName)) {
              ghostRobot.setJointValue(jointName, q);
            }
          }
        }
      }
    };

    events.onerror = () => {
      $('status').textContent =
        'web odpojen';

      $('dot').classList.remove('live');
    };

    setInterval(() => {
      const now =
        performance.now();

      const elapsedSeconds =
        (now - rateTime) / 1000;

      $('rate').textContent =
        `${(packetCount / elapsedSeconds).toFixed(1)} Hz`;

      packetCount = 0;
      rateTime = now;

      if (
        lastPacket &&
        now - lastPacket > 1500
      ) {
        $('status').textContent =
          'bez UDP dat';

        $('dot').classList.remove('live');
      }
    }, 1000);


/*
     * ============================================================
     * PERIODICKÉ NAČÍTÁNÍ MÉDIÍ
     * ============================================================
     */

    for (
      const id of [
        'streamLidar',
        'streamRgbd',
        'streamCamera',
        'streamD455Camera'
      ]
    ) {
      $(id).addEventListener(
        'change',
        setStreams
      );
    }

    $('useImu').addEventListener(
      'change',
      () => {
        if (!$('useImu').checked) {
          robotFrame.quaternion.identity();
        }
      }
    );

    setInterval(
      () => updatePointCloud(
        'lidar',
        lidarPoints
      ),
      350
    );

    setInterval(
      () => updatePointCloud(
        'rgbd',
        rgbdPoints
      ),
      350
    );

    setInterval(
      () => {
        if ($('streamCamera').checked) {
          $('cameraImage').src =
            `/camera.jpg?t=${Date.now()}`;
        }
      },
      150
    );

    buildIkInputs('left');
    buildIkInputs('right');
    fetch('/api/arm-collision/status', {cache:'no-store'})
      .then(r => r.json()).then(status => {
        robotControl.collisionAvailable = Boolean(status.available);
        $('armCollisionStatus').textContent = status.available ? 'READY' : 'UNAVAILABLE';
        $('armCollisionStatus').className = status.available ? 'ok' : 'bad';
        if (!status.available && status.error) $('armCollisionStatus').title = status.error;
      }).catch(() => {
        robotControl.collisionAvailable = false;
        $('armCollisionStatus').textContent = 'ERROR';
        $('armCollisionStatus').className = 'bad';
      });

    fetch('/api/arm-ik/status', {cache:'no-store'})
      .then(r => r.json()).then(status => {
        robotControl.ikAvailable = Boolean(status.available);
        $('armIkStatus').textContent = status.available ? 'READY' : 'UNAVAILABLE';
        $('armIkStatus').className = status.available ? 'ok' : 'bad';
        $('armModeIk').disabled = !status.available;
        if (!status.available && status.error) $('armModeIk').title = status.error;
      }).catch(() => {$('armModeIk').disabled = true;});
    installRobotControl();
    installArmRawControl();
    installExternalControl();
    setInterval(refreshIkEeMarkers, 350);

    fetch('/api/streams')
      .then(response => response.json())
      .then(state => {
        $('streamLidar').checked =
          Boolean(state.lidar);

        $('streamRgbd').checked =
          Boolean(state.rgbd);

        $('streamCamera').checked =
          Boolean(state.camera);

        $('streamD455Camera').checked =
          Boolean(state.d455_camera);

        setStreams();
      })
      .catch(() => {});

    /*
     * ============================================================
     * RESIZE A RENDER LOOP
     * ============================================================
     */

    addEventListener(
      'resize',
      () => {
        camera.aspect =
          innerWidth / innerHeight;

        camera.updateProjectionMatrix();

        renderer.setSize(
          innerWidth,
          innerHeight
        );
      }
    );

    renderer.setAnimationLoop(
      () => {
        controls.update();
        renderer.render(
          scene,
          camera
        );
      }
    );
