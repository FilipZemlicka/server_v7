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
