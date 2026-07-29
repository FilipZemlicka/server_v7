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
