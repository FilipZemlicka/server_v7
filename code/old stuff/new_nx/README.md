# G1 NX

Přehledně rozdělená verze původního `g1_process_manager.py` a `g1_nx.toml`.
Původní soubory zůstávají beze změny.

## Spuštění

Z kořenové složky `~/code`:

```bash
python3 new_nx/start.py
```

Nebo přímo ze složky `new_nx`:

```bash
python3 start.py
```

Konfiguraci lze volitelně zadat ručně:

```bash
python3 new_nx/start.py new_nx/config/g1_nx.toml
```

Program se ukončuje pomocí `Ctrl+C`. Manager pak zastaví všechny služby v
opačném pořadí, než v jakém je spustil.

## Struktura

```text
new_nx/
├── start.py                         # jediný spouštěcí soubor
├── config/
│   └── g1_nx.toml                   # služby, argumenty, síť a restarty
├── nx_manager/
│   ├── cli.py                       # zpracování příkazové řádky
│   ├── config.py                    # načtení TOML konfigurace
│   ├── process.py                   # start/stop jednoho procesu
│   └── supervisor.py                # dohled a restart všech procesů
└── services/
    ├── control/
    │   └── robot_command_receiver.py
    ├── media/
    │   ├── lidar_tcp_sender.py
    │   └── realsense_tcp_sender.py
    └── telemetry/
        └── telemetry_udp_sender.py
```

## Nastavení

Veškeré provozní hodnoty jsou v `config/g1_nx.toml`. Každá sekce
`[[process]]` představuje jednu službu:

- `enabled` službu zapne nebo vypne,
- `restart` určuje automatický restart po pádu,
- `restart_delay` je prodleva před restartem,
- `setup` připraví virtuální prostředí nebo ROS,
- `command` obsahuje samotný příkaz služby.

Logy zůstávají stejně jako dříve v `~/g1_logs/nx`.

## Současná chůze a ovládání rukou

Přijímač dovoluje mít současně zapnuté `walk_enable` a `arm_raw_enable`.
Nezáleží na tom, který z těchto dvou příkazů přijde jako první.

`arm_sdk` ovládá klouby rukou a současně drží tři klouby pasu také během
chůze. Cílem pasu není natvrdo nula: při `arm_raw_enable` se zachytí jeho
aktuální fyzická poloha a ta se drží. Zapnutí proto nevytvoří skok do jiné
polohy. Toto chování odpovídá G1 motion programu, ve kterém uvolnění pasu
pomocí `mode = 0` ponechalo pánev bez aktivního řízení.

Přechody do bezpečnostních a postojových režimů (`damp`, `zero_torque`,
`locked_standing`, `sit` a `disarm`) nadále chůzi nebo raw ovládání rukou
vypínají podle původních pravidel.

## Současná chůze a ovládání rukou

Přijímač podporuje aktivní `walk_enable` a `arm_raw_enable` současně.
Během chůze zůstává pas pod kontrolou locomotion systému a `arm_sdk` ovládá
paže. Mimo chůzi drží `arm_sdk` také zachycenou polohu pasu.

Doporučené pořadí je:

1. aktivovat řízení robota (`arm`),
2. přejít do `regular_mode` nebo `running_mode`,
3. povolit chůzi (`walk_enable`),
4. povolit raw ovládání paží (`arm_raw_enable`),
5. posílat současně `velocity` a `arm_raw_set_targets`.

Příkazy `damp`, `zero_torque` a `locked_standing` nadále z bezpečnostních
důvodů chůzi i raw ovládání rukou ukončují.
