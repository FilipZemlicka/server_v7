# External Control Client pro Unitree G1

`external_control_client.py` je jednoduché Python rozhraní pro ovládání rukou
a směru chůze robota G1 z neuronové sítě, vlastní řídicí smyčky nebo přehrávače
trajektorií.

Klient komunikuje s `server_v7` přes HTTP. Přímou komunikaci s NX receiverem,
FSM robota a `rt/arm_sdk` zajišťuje server.

## Bezpečnost

Před prvním spuštěním:

- robot musí být v bezpečném prostoru a připravený na pohyb,
- musí být možné okamžitě použít fyzický emergency stop,
- nejprve testuj s malými úhly a nízkými rychlostmi,
- při `LockedStandingArms` robot aktivně nebalancuje,
- vypnutý self-collision filtr dovolí poslat geometricky nebezpečný pohyb.

Externí ovládání nenahrazuje hardwarové bezpečnostní mechanismy.

## Spuštění serveru

Na PC připojeném k robotovi:

```bash
cd ~/G1/server_v7/pc_server
python3 run_server.py --config server_config.json
```

Výchozí webové rozhraní je:

```text
http://192.168.124.101:8080
```

Adresu uprav podle IP počítače, na kterém běží server.

## Příprava robota

V panelu **Locomotion**:

1. Připoj se k NX receiveru.
2. Stiskni `ARM`.
3. Nastav FSM požadovaný vybranou třídou.

| Python třída | Požadovaný stav | Ovládání pasu | Chůze |
| --- | --- | --- | --- |
| `LockedStandingArms` | Locked standing, FSM 4 | Arm SDK drží pas | Ne |
| `BalancedStandingArms` | Regular, FSM 501 | Locomotion controller | Ne |
| `WalkingArms` | Regular, FSM 501 | Locomotion controller | Ano |

Externí klient FSM automaticky nemění. Při nesprávném FSM aktivaci odmítne.

## Webová session versus Python session

Webový panel a Python program vytvářejí dvě různé externí session.

Pokud chceš řídit robota Python skriptem:

- ve webu nemačkej `ENABLE EXTERNAL CONTROL`,
- web použij pouze pro `ARM` a nastavení FSM,
- session vytvoří přímo Python metoda `start()` nebo blok `with`.

V jednu chvíli může externí ovládání vlastnit pouze jeden klient.

## Nejjednodušší příklad

```python
from external_control_client import LockedStandingArms

with LockedStandingArms(
    "http://192.168.124.101:8080",
    self_collision=True,
) as robot:
    robot.set_arms({
        "right_wrist_yaw": 0.25,
    })
```

Blok `with`:

1. vytvoří externí session,
2. ověří FSM robota,
3. zapne Arm SDK,
4. spustí heartbeat,
5. při opuštění bloku zastaví chůzi a uvolní Arm SDK.

## Dostupné třídy

### LockedStandingArms

Pouze ovládání rukou v Locked standing, FSM 4. Robot neprovádí aktivní
locomotion balancing. Arm SDK drží zachycenou polohu pasu.

```python
from external_control_client import LockedStandingArms

with LockedStandingArms(SERVER_URL) as robot:
    robot.set_arms({"right_wrist_roll": 0.2})
```

### BalancedStandingArms

Ovládání rukou při stání v Regular FSM 501. Locomotion controller stále
balancuje a vlastní pas, ale externí klient neposílá rychlost chůze.

```python
from external_control_client import BalancedStandingArms

with BalancedStandingArms(SERVER_URL) as robot:
    robot.set_arms({
        "left_elbow": 0.8,
        "right_elbow": 0.8,
    })
```

### WalkingArms

Současné ovládání rukou a normalizovaného směru chůze v Regular FSM 501.

```python
from external_control_client import WalkingArms

with WalkingArms(SERVER_URL) as robot:
    robot.step(
        arms={
            "left_elbow": 0.7,
            "right_elbow": 0.7,
        },
        velocity={
            "x": 0.2,
            "y": 0.0,
            "yaw": 0.0,
        },
    )
```

## Cíle kloubů rukou

Kloubní cíle se zadávají v radiánech jako slovník:

```python
robot.set_arms({
    "right_wrist_yaw": 0.3,
    "right_elbow": 1.0,
})
```

Nemusíš posílat všechny klouby. Klouby, které ve slovníku nejsou, si zachovají
předchozí cíl.

Podporované názvy:

```text
left_shoulder_pitch
left_shoulder_roll
left_shoulder_yaw
left_elbow
left_wrist_roll
left_wrist_pitch
left_wrist_yaw

right_shoulder_pitch
right_shoulder_roll
right_shoulder_yaw
right_elbow
right_wrist_roll
right_wrist_pitch
right_wrist_yaw
```

NX receiver omezuje absolutní vstup každého kloubu na rozsah `-3.2` až
`+3.2` rad. To je pouze obecná ochrana vstupu, nikoliv doporučený mechanický
rozsah konkrétního kloubu.

## Ovládání chůze

Chůze je dostupná pouze přes `WalkingArms`.

```python
robot.set_velocity(x=0.2, y=0.0, yaw=-0.1)
```

Nebo společně s rukama:

```python
robot.step(
    arms={"right_wrist_yaw": 0.2},
    velocity={"x": 0.2, "y": 0.0, "yaw": -0.1},
)
```

Hodnoty rychlosti jsou normalizované do rozsahu `[-1, 1]`:

- `x`: dopředu `+`, dozadu `-`,
- `y`: doleva `+`, doprava `-`,
- `yaw`: otáčení doleva `+`, doprava `-`.

Normalizované hodnoty se na NX násobí aktivním rychlostním limitem. Nejsou to
přímo metry za sekundu ani radiány za sekundu.

Pro zastavení:

```python
robot.set_velocity(x=0.0, y=0.0, yaw=0.0)
```

Pokud přestanou přicházet velocity příkazy, NX velocity watchdog robota
automaticky zastaví.

## Plynulá trajektorie

```python
import math
import time

from external_control_client import LockedStandingArms

SERVER_URL = "http://192.168.124.101:8080"
HZ = 20.0
DURATION = 6.0

with LockedStandingArms(SERVER_URL, self_collision=True) as robot:
    started = time.monotonic()

    while time.monotonic() - started < DURATION:
        elapsed = time.monotonic() - started
        angle = 0.3 * math.sin(2.0 * math.pi * elapsed / DURATION)

        robot.set_arms({
            "right_wrist_yaw": angle,
        })
        time.sleep(1.0 / HZ)
```

Kompletní spustitelný příklad je v:

```text
examples/locked_standing_right_wrist.py
```

Příklad, který načte skutečnou počáteční konfiguraci, přesune všech 14 kloubů
do jedné pózy a následně se vrátí, je v:

```text
examples/locked_standing_all_joints.py
```

Aktuální měřené polohy lze načíst také samostatně:

```python
start_pose = robot.get_arm_positions()
```

## Použití s neuronovou sítí

Výstup sítě před odesláním převeď na obyčejné Python hodnoty:

```python
from external_control_client import WalkingArms

with WalkingArms(SERVER_URL, self_collision=True) as robot:
    while running:
        action = policy(observation)

        robot.step(
            arms={
                "left_shoulder_pitch": float(action[0]),
                "left_elbow": float(action[1]),
                "right_shoulder_pitch": float(action[2]),
                "right_elbow": float(action[3]),
            },
            velocity={
                "x": float(action[4]),
                "y": float(action[5]),
                "yaw": float(action[6]),
            },
        )
```

Je vhodné ještě před `robot.step()` aplikovat vlastní:

- omezení rozsahu výstupu,
- omezení rychlosti změny,
- filtrování nebo interpolaci,
- kontrolu NaN a nekonečných hodnot,
- detekci neplatného observation stavu.

## Self-collision

Zapnutí při vytvoření klienta:

```python
with LockedStandingArms(
    SERVER_URL,
    self_collision=True,
) as robot:
    ...
```

Vypnutí:

```python
with LockedStandingArms(
    SERVER_URL,
    self_collision=False,
) as robot:
    ...
```

Změna za běhu:

```python
robot.set_self_collision(False)
robot.set_self_collision(True)
```

Při zapnutém filtru server před odesláním kontroluje trajektorii mezi aktuální
a cílovou konfigurací. Nebezpečný cíl může být omezen nebo odmítnut.

## Ruční řízení životního cyklu

Místo `with` lze použít explicitní metody:

```python
robot = LockedStandingArms(SERVER_URL)

try:
    robot.start()
    robot.set_arms({"right_wrist_yaw": 0.2})
finally:
    robot.close()
```

Použití `try/finally` je důležité, aby se session korektně ukončila i při
výjimce.

## Heartbeat a watchdog

Klient po `start()` automaticky spustí heartbeat thread. Pokud server heartbeat
déle než 3 sekundy nedostane:

1. pošle STOP,
2. zakáže chůzi,
3. uvolní Arm SDK,
4. zruší externí session.

Heartbeat nepotvrzuje, že robot fyzicky provedl každý pohyb. Potvrzuje pouze
živé spojení mezi externím klientem a PC serverem.

## Řešení častých chyb

### `requires FSM 4` nebo `requires FSM 501`

Robot je v nesprávném režimu. Přepni FSM v panelu Locomotion a spusť klienta
znovu.

### `external control is already owned by another session`

Externí ovládání už zapnul web nebo jiný Python program. Ukonči původní
session. Pro Python řízení nemačkej ve webu `ENABLE EXTERNAL CONTROL`.

### `invalid or expired external control session`

Session překročila heartbeat timeout, server se restartoval nebo ji ukončil
nouzový příkaz. Zavři klienta a vytvoř novou session.

### `self-collision blocked`

Collision guard vyhodnotil pohyb jako nebezpečný. Zmenši změnu kloubů nebo
zvol jinou trajektorii. Vypnutí filtru používej pouze při kontrolovaném testu.

### `HTTP 400`

Novější klient za HTTP kódem vypíše také konkrétní zprávu serveru. Rozhodující
je text uvedený za `server returned HTTP 400`.

### `cannot reach ...`

Zkontroluj:

- zda běží `run_server.py`,
- IP adresu v `SERVER_URL`,
- port 8080,
- síťové spojení a firewall.

## Nouzové ukončení

Webová tlačítka STOP a DAMPING mají před externí session přednost. Jejich
použití session zruší. Python program poté musí vytvořit novou session.

Pro běžné ukončení programu použij `Ctrl+C`. Pokud je klient uvnitř bloku
`with`, zavolá se `close()` a ovládání se uvolní.
