# Notaus — Technik

Richtet sich an Entwickler. Welche Topics die Halt-Wege benutzen und welcher
Node was tut. Bedienung: [51-A-Notaus.md](51-A-Notaus.md).

## Topics

| Topic | Typ | Sender | Empfänger |
|---|---|---|---|
| `/g1pilot/emergency_stop` | Bool | Demo-GUI, `ps4_arm_teleop` (PS), Handy über die Demo-GUI (`phone/link.py`), alter Joystick | `arm_controller`, `loco_client` / `loco_sim`, Inspire-Bridge, `ps4_arm_teleop`, `ps4_walk`, GUIs |
| `/g1pilot/full_emergency_stop` | Bool | `ps4_arm_teleop` (R1 + L1 + PS 1,5 s), Demo-GUI (VOLL-NOTAUS 1,5 s halten) | `arm_controller`, `loco_client` / `loco_sim`, Demo-GUI |
| `/g1pilot/start` | Bool | Demo-GUI-Startleiste, Handy | quittiert in `arm_controller`, `loco_client` / `loco_sim` |

Die Demo-GUI hört selbst auf `/g1pilot/emergency_stop`, damit ein NOT-HALT
vom Controller dort angezeigt wird (`demo_gui._external_estop`), ebenso
auf `/g1pilot/full_emergency_stop` (`demo_gui._enter_full_estop`: Startleiste
»VOLL-NOTAUS quittieren«).

Der GUI-Knopf VOLL-NOTAUS (`demo_ui.HoldButton`, `FULL_ESTOP_HOLD_S` = 1,5 s
in `demo_gui.py`) sendet beim Drücken den normalen NOT-HALT
(`demo_gui.emergency_stop`) und nach Ablauf in derselben Reihenfolge wie der
Controller zuerst `/g1pilot/full_emergency_stop`, dann
`/g1pilot/emergency_stop` (`demo_gui.full_emergency_stop`). `arm_controller`
schaltet zusätzlich die Taille schlaff.

»Roboter zurücksetzen« (Sim) sendet nach einem NOT-HALT zweimal `/g1pilot/start`:
das erste quittiert in `loco_sim` nur, das zweite setzt zurück (HOLD).

## Wer was tut

| Node | NOT-HALT | Voll-Notaus | `/g1pilot/start` |
|---|---|---|---|
| `arm_controller` (`_on_emergency_stop`) | Latch `estop_active`, Arme schlaff (`_publish_arm_slack`, jedes Tick), `arm_sdk`-Gewicht bleibt 1 (sonst posiert der Onboard-Regler die Arme), geplante Bewegung und Marker-Ziele abbrechen, Hüftdrehung hält auf Sollwert, Taille gehalten (`estop_waist_hold`) | wie NOT-HALT, zusätzlich Taille passiv | Latch weg, Taille wieder halten (Rampe ab Messung); real (`estop_ack_return_arms`): Arme an der Messung übernehmen, geplant in `_onboard_q`, dann Gewicht 1→0 (`_estop_ack_return` → `_start_release`); Sim bzw. Parameter aus: schlaff bis ENABLE |
| `loco_client` (real) | `_halt_legs`: `StopMove` immer, `Damp` nur mit `estop_damp_legs`; Gehen gesperrt | `Damp` zuerst, dann `StopMove` | Standby; Beine stehen geblieben → Onboard-Modus unverändert; Walk-Modus wird übernommen. Nach Voll-Notaus nur quittieren, bleibt Damp |
| `loco_sim` | Beine stehen weiter (wie real): STAND hält, WALK bremst mit cmd = 0 aus und geht in den PD-STAND (`SettleGate`), HOLD/DAMP bleiben; Arme aus; START BALANCING/WALKING und Gehbefehle gesperrt; kein automatischer Wechsel nach DAMP (DAMP nur über den Voll-Notaus). `estop_damp_legs` (`G1_ESTOP_DAMP_LEGS`) = alt: DAMP | DAMP, Arme aus | nach NOT-HALT im Stehen nur quittieren (bleibt STAND/WALK), sonst HOLD |
| Inspire-Bridge | beide Hände `set_enabled(False)`, halten Position | — | — |
| `ps4_arm_teleop` | Latch, LED rot, ignoriert alles außer PS | sendet nach 1,5 s Halten (mit Vibration, `FULL_ESTOP_HOLD_S`) | — |
| `ps4_walk` | Latch, Gehen gesperrt, bis L2 einmal losgelassen | — | — |

RPCs am echten G1 laufen über eigene Callback-Gruppen
(`_estop_group`, `_full_estop_group`) und `_robot_rpc_urgent`, damit ein
hängender Gehbefehl den Halt nicht verzögert. Antwort-Codes stehen im Log
(„EMERGENCY STOP: StopMove (Code 0) …“).

## Parameter

| Env (`docker-compose.yml`) | Parameter | Default | Node |
|---|---|---|---|
| `G1_ESTOP_DAMP_LEGS` | `estop_damp_legs` | `0` / `false` | `loco_client` |
| `G1_ESTOP_WAIST_HOLD` | `estop_waist_hold` | `true` | `arm_controller` |
| `G1_ESTOP_ACK_RETURN_ARMS` | `estop_ack_return_arms` | `1` / `true` | `arm_controller` (nur real) |
| `G1_PS4_PS_ESTOP` | `ps_estop` | `1` | `ps4_arm_teleop` |
| `G1_XBOX_PS_BUTTON` | | `xbox` | `ps4_joystick` (Xbox) |
| | `full_estop_resume_s` | `4.0` | `ps4_arm_teleop`: Funkabriss im Voll-Notaus-Halten bis so lange überbrücken (0 = jede Lücke > 0,3 s fängt neu an) |
| | `full_estop_confirm_s` | `0.3` | `ps4_arm_teleop`: nach dem Abriss so lange frisch halten, bevor ausgelöst wird |
| `G1_XBOX_BT_RUMBLE` | `xbox_bt_rumble_scale` | `0.5` | `ps4_joystick`: Vibrationsstärke Xbox über Bluetooth |
| `G1_PHONE_VIEW_ESTOP` | | `1` | Handy-Gateway |

## Zeitgrenzen ohne Notaus-Taste

| Wo | Grenze | Wirkung |
|---|---|---|
| `ps4_walk` | 0,3 s kein `/joy` | einmal Stopp |
| `ps4_arm_teleop` | 0,5 s kein `/joy` beim Voll-Notaus-Halten | Vibration aus, Halten pausiert; > 4 s → verworfen, ≤ 4 s und Kombination noch gedrückt → weiter, Auslösen frühestens 0,3 s nach Rückkehr |
| `loco_client` | 0,5 s kein Gehbefehl | `StopMove` |
| G1-Firmware | `Move()` gilt 1 s | Roboter hält von selbst |
| Handy | 1,5 s kein Status | alles außer NOT-HALT gesperrt ([12-T-Handy.md](12-T-Handy.md#zeiten)) |

## Tests

| Test | Inhalt |
|---|---|
| `test/test_arm_controller_real.py` | NOT-HALT/Voll-Notaus am Fake-G1: Arme schlaff, kein Onboard-Snap, Taille, Quittieren |
| `test/test_loco_client_real.py` | `StopMove` ohne Damp, `estop_damp_legs`, Voll-Notaus-Damp, Quittieren im Walk |
| `test/test_loco_client_ps4_walk.py` | Gehen nach NOT-HALT gesperrt |
| `test/test_ps4_arm_teleop_node.py` | PS, R1 + L1 + PS, Sperre |
| `test/test_ps4_walk_node.py` | Latch und Abriss beim Gehen |
| `test/test_gui_external_estop.py` | Demo-GUI zeigt einen NOT-HALT von außen |
| `test/test_loco_sim_estop.py` | `loco_sim`: NOT-HALT im Stand/Gehen, Sperre, Voll-Notaus DAMP, Quittieren, Sicherheitsnetz |
| `test/test_demo_gui_full_estop.py` | Demo-GUI-Knopf VOLL-NOTAUS: Halten, Abbruch, Reihenfolge, Anzeige von außen, Quittieren |
| `test/test_phone_demo_gui.py` | NOT-HALT vom Handy |

Alle in der Gruppe `test/run_tests.sh sicherheit` ([60-A-Tests.md](60-A-Tests.md)).
