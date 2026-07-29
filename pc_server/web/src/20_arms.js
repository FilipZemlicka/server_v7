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
