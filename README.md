# Unitree G1 – modulární řízení a webové rozhraní

Tento balíček rozděluje původní dlouhé skripty podle odpovědností. Funkce zůstávají stejné: UDP příkazy, FSM 501/802, watchdog, současná chůze a řízení rukou, IK, self-collision, telemetrie, kamera a point cloudy.

## Strom projektu

```text
g1_modular_project/
├── nx/                         # běží na Jetson/NX v robotovi
│   ├── run_receiver.py         # jediný spouštěcí soubor receiveru
│   ├── g1_robot_command_sender.py
│   └── g1_nx/
│       ├── constants.py        # FSM, protokol, indexy motorů
│       ├── models.py           # CommandTask
│       ├── arm_controller.py   # rt/arm_sdk; při chůzi uvolní pas
│       ├── receiver.py         # UDP, validace, FSM, watchdog
│       └── cli.py              # argparse a signály
├── pc_server/                  # běží na počítači 192.168.124.101
│   ├── run_server.py           # composition root / spuštění
│   ├── server_config.json
│   ├── g1_server/
│   │   ├── config.py           # JSON + CLI konfigurace
│   │   ├── context.py          # explicitní závislosti aplikace
│   │   ├── state.py            # sdílený thread-safe stav
│   │   ├── constants.py        # klouby a povolené akce
│   │   ├── robot_client.py     # UDP request/ACK klient
│   │   ├── telemetry.py        # UDP telemetrie + SSE fan-out
│   │   ├── media.py            # TCP kamera/pointcloud
│   │   ├── stream_control.py   # zapínání streamů na NX
│   │   ├── ik_solver.py        # Pinocchio IK
│   │   └── http_handler.py     # HTTP API a statické soubory
│   ├── collision/
│   │   ├── self_collision_guard.py
│   │   └── self_collision_process.py
│   └── web/
│       ├── index.html          # pouze struktura stránky
│       ├── static/
│       │   ├── styles.css
│       │   └── app.js          # vygenerovaný browser bundle
│       └── src/                # editovatelné menší JS části
│           ├── 00_bootstrap.js
│           ├── 10_locomotion.js
│           ├── 20_arms.js
│           ├── 30_scene.js
│           ├── 40_streams.js
│           ├── 50_telemetry.js
│           └── 60_runtime.js
└── tools/build_web.py          # po změně web/src vytvoří app.js
```

## Proč je struktura takto rozdělena

- `run_server.py` a `run_receiver.py` pouze skládají komponenty a spouštějí aplikaci.
- Síťové transporty nemají obsahovat IK ani logiku GUI.
- IK nezná HTTP server; dostává collision guard explicitně přes atribut `collision_guard`.
- HTTP handler používá `AppContext`, takže není závislý na globálních proměnných původního monolitu.
- Frontend je editován v očíslovaných zdrojových částech. Prohlížeč načítá jeden sestavený `app.js`, takže sdílené proměnné z původní aplikace zůstávají kompatibilní bez bundleru Node.js.

## Instalace na NX

Zkopíruj adresář `nx` například do `~/code/g1_control` a spusť:

```bash
cd ~/code/g1_control/nx
source ~/venvs/unitree_sdk2/bin/activate
python3 run_receiver.py \
  --dds-iface enP8p1s0 \
  --listen-ip 0.0.0.0 \
  --port 5009 \
  --allowed-ip 192.168.124.101 \
  --token TVUJ_TOKEN
```

Současná chůze a `rt/arm_sdk` je povolena pouze ve firmwarově ověřeném
locomotion FSM. Výchozí hodnota je Regular FSM 501 a lze ji změnit parametrem
`--arm-walk-fsm-id`. Hodnota `-1` současnou chůzi a řízení rukou úplně zakáže.
Receiver při chůzi neposílá aktivní povely pro klouby pasu, ale samotné nulové
`mode/kp/kd/tau` nepředstavují předání vlastnictví kloubu. Pas zůstává bezpečně
řízen locomotion controllerem pouze tehdy, když běží kompatibilní hlavní motion
program robota. Před přechodem do jiného FSM receiver nejprve sníží Arm SDK
weight na nulu.

## Instalace na PC

Do `pc_server/` přidej používané URDF a mesh soubory, poté:

```bash
cd g1_modular_project/pc_server
python3 run_server.py --config server_config.json
```

Web je na `http://localhost:8080`.

## Druhá RGB kamera RealSense D455

Server poslouchá samostatný D455 JPEG sender na TCP portu `5011` (položka
`network.d455_media_port` v `pc_server/server_config.json`). Sender zadaný pro
D455 spusť s cílem na PC server a se stejným ROS topicem, který vytváří launch
s namespace/name `d455`:

```bash
python3 realsense_d455_image_sender.py \
  --target-ip 192.168.124.101 \
  --target-port 5011 \
  --camera-topic /d455/d455/color/image_raw \
  --source-name realsense_d455
```

Ve webovém panelu **Datové streamy** zapni checkbox **RealSense D455 kamera**.
Checkbox ovládá jen vizualizaci; samostatný sender nemá řídicí UDP socket a
odesílá snímky stále. JPEG je dostupný také na `/camera/d455.jpg`.

## Úprava frontendu

Neupravuj primárně `web/static/app.js`; je generovaný. Uprav soubory ve `web/src/` a spusť:

```bash
cd g1_modular_project
python3 tools/build_web.py
```

## Externí řízení neuronovou sítí nebo trajektorií

Webový panel **Ext. ovládání** vytvoří výhradní session pro jeden externí
program. Před aktivací nastav v panelu Locomotion požadovaný stav: FSM 4 pro
ruce bez balancování, nebo FSM 501 pro balancování a chůzi. K dispozici jsou
tři třídy v `pc_server/external_control_client.py`:

Podrobný návod, bezpečnostní poznámky a příklady jsou v
[`pc_server/EXTERNAL_CONTROL_README.md`](pc_server/EXTERNAL_CONTROL_README.md).

```python
from external_control_client import WalkingArms

with WalkingArms("http://192.168.124.101:8080", self_collision=True) as robot:
    robot.step(
        arms={
            "left_shoulder_pitch": 0.2,
            "left_elbow": 1.0,
            "right_shoulder_pitch": 0.2,
            "right_elbow": 1.0,
        },
        velocity={"x": 0.25, "y": 0.0, "yaw": 0.0},
    )
```

- `LockedStandingArms`: pouze ruce v FSM 4, Arm SDK drží pas.
- `BalancedStandingArms`: ruce v FSM 501, locomotion balancuje a řídí pas.
- `WalkingArms`: ruce i normalizovaný směr chůze v FSM 501.

Vstupy rychlosti `x`, `y`, `yaw` jsou v rozsahu `[-1, 1]` a násobí se
rychlostním profilem NX receiveru. Úhly rukou jsou v radiánech. Session posílá
heartbeat; po jeho ztrátě po dobu 3 sekund server zastaví chůzi a uvolní Arm SDK. Self-collision
lze změnit parametrem `self_collision` nebo metodou
`set_self_collision()`. Vypnutí filtru je nebezpečné a neruší fyzické limity,
watchdog ani kontrolu rozsahu kloubů na NX.

## Kontrola syntaxe

```bash
python3 -m compileall nx pc_server
```

## Důležité externí soubory

Balíček záměrně nekopíruje velké modelové assety. Pro výpočty musí být vedle `pc_server/server_config.json` collision/IK URDF. Pro načtení v prohlížeči zároveň ulož zobrazovací URDF a meshe do `pc_server/web/`:

- `G1_urdf.urdf`
- `G1_collision_fast.urdf`
- složka meshů, na kterou odkazuje URDF
- případně `G1_urdf_ghost.urdf`, pokud ho frontend používá
