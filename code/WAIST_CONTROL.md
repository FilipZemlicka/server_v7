# Ovládání pasu ze serveru

Po `arm` a `arm_raw_enable` lze posílat polohy pasu stejným příkazem
`arm_raw_set_targets` jako polohy paží. Následující fragment patří do běžné
obálky `g1_robot_command_v1` se `seq`, tokenem, časem a TTL:

```json
{
  "action": "arm_raw_set_targets",
  "args": {
    "targets": {
      "waist_yaw": 0.15,
      "waist_roll": 0.0,
      "waist_pitch": 0.0
    }
  }
}
```

Všechny polohy jsou v radiánech. Lze poslat pouze jednu osu nebo kombinovat
pas a paže v jednom `targets`. Osy, které příkaz neobsahuje, se nemění.
Bez příkazu pro pas zůstává dosavadní chování každé varianty přijímače.
Po explicitním příkazu zůstává poslední cíl v platnosti i při dalších
příkazech pouze pro paže. Opětovné `arm_raw_enable` cíle pasu vymaže a znovu
zachytí aktuální fyzickou polohu.

Pohyb ke zvolenému cíli je omezen rychlostí `--waist-joint-speed` (výchozí
0,20 rad/s). Dosavadní `--waist-kp` a `--waist-kd` se nemění.
Přijímané rozsahy vycházejí z lokálního modelu G1 29 DoF
(`GR00T-WholeBodyControl/decoupled_wbc/control/robot_model/model_data/g1/g1_29dof.urdf`):

| Kloub | Minimum | Maximum |
| --- | ---: | ---: |
| `waist_yaw` | -2.618 | 2.618 |
| `waist_roll` | -0.52 | 0.52 |
| `waist_pitch` | -0.52 | 0.52 |

Nejde o záruku stability v celém rozsahu při chůzi. Na robotovi dosud
nebyl ověřen pohyb ani souběh s chůzí.
Neplatná hodnota nebo neznámý kloub odmítne celý příkaz chybovou odpovědí.

Status `arm_raw` obsahuje `waist_actual_q` (měřené polohy),
`waist_target_q` (pouze explicitně zadané cíle) a stávající `waist_hold_q`
(polohu, ke které se výstup aktuálně posunul).

Podpora je v `g1_robot_command_receiver.py`,
`new_nx/services/control/robot_command_receiver.py` a v modulárním
`g1_nx/arm_controller.py` používaném přes `run_receiver.py`.
Historické soubory `v3`, `v4` a `old stuff` se nemění.
V modulární variantě zůstávají za chůze nezadané osy pasu uvolněné pro
locomotion; explicitně zadané osy přebírá `arm_sdk`. Ostatní dvě varianty
nadále drží i nezadané osy pasu během chůze.

Změny se projeví po restartu příslušného přijímače. Testy bez připojení
k robotovi: `python3 -m unittest discover -s tests -v`.
