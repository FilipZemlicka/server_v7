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
