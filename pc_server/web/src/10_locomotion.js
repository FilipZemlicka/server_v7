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
