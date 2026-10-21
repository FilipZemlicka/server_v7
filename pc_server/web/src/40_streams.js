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
