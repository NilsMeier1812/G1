# V8 Not-Halt, Ausfall und Zielsprung — Anleitung

## Zweck

Misst gegen die Attrappe (`FakeG1` aus `test/test_arm_controller_real.py`)
und in der Simulation:

- **Not-Halt je Bedienweg**: Zeit vom Auslösen bis zum geänderten Befehl an
  der Herstellerschnittstelle (erstes `rt/arm_sdk`-Kommando mit Gewicht > 0
  und allen Arm-kp = 0).
- **Ausfall** eines Bedienwegs bzw. der Verbindung: Zeit bis die Bewegung
  hält (Kommandos ändern sich 0,2 s lang um höchstens 1e-4 rad).
- **Zielsprung**: größte Geschwindigkeit der Hand, wenn das Hand-Ziel
  springt (Vorwärtskinematik der kommandierten Gelenkwinkel).

Je Fall mindestens 100 Wiederholungen (Standard `--wdh 100`); ausgegeben
werden Median, 95-%-Wert und Maximum (plus volle Verteilung).

| Fall | Auslösen | Antwort |
|---|---|---|
| `nothalt_topic` | Bool auf `/g1pilot/emergency_stop` (so senden Demo-GUI-Knopf und Handy) | erstes Slack-Kommando |
| `nothalt_ps` | Joy-Nachricht mit PS-Taste an `ps4_arm_teleop` | erstes Slack-Kommando |
| `vollnotaus` | R1 + L1 + PS gehalten (1,5 s) | erstes Slack-Kommando (der PS-Druck löst schon den normalen NOT-HALT aus), Zeit bis `/g1pilot/full_emergency_stop`, Zeit bis die Taille schlaff ist; netto = minus Haltezeit |
| `ausfall_joy` | Joy-Strom reißt während eines Jogs ab | Halt |
| `ausfall_ziel` | Strom von Hand-Zielen (`/g1pilot/hand_goal`) reißt ab | Halt |
| `ausfall_zustand` | nur Attrappe: `rt/lowstate` liefert während einer geplanten Fahrt nichts Neues | Halt (oder keiner) |
| `zielsprung` | Hand-Ziel springt um `--sprung` (15 cm), zufällige Richtung | größte Handgeschwindigkeit (je Kommando und über 20 ms) |

Vor `ausfall_joy`, `ausfall_ziel` und `zielsprung` fahren die Arme geplant
in eine feste Ausgangslage, damit die Hand über die Wiederholungen nicht
abwandert.

## Aufruf

**Attrappe** (kein Roboter, keine Sim nötig; braucht ROS 2, pinocchio und
pytest wie die Tests):

```bash
python3 tools/eval/v8_nothalt.py --ziel attrappe                 # alle Fälle, je 100
python3 tools/eval/v8_nothalt.py --ziel attrappe --faelle nothalt_topic --wdh 200
```

Der `arm_controller` läuft im Realbetriebs-Modus mit den Parametern aus
`bringup_real` (u. a. `ee_velocity_limit` 0,25 m/s, `arm_accel_limit` 3,0,
`max_tracking_error` 0,3) in einer abgeschotteten ROS-Domain
(`--domain`, Standard 87, nur localhost). `ps4_arm_teleop` startet als
eigener Prozess in derselben Domain.

**Simulation** (nur Sim, das Werkzeug sendet Befehle):

```bash
HOLD_BASE_MODE=weld G1_PS4_ARMS=1 ./start.sh     # Basis fest, Controller-Node an
python3 tools/eval/v8_nothalt.py --ziel sim
```

Seit BA-Stable `b58d319` lässt loco_sim beim NOT-HALT die Beine stehen wie der
echte G1, die NOT-HALT-Fälle gehen also auch mit freier Basis. Der Voll-Notaus
dämpft die Beine weiter, mit freier Basis fällt der G1 dann um; für den Fall
`vollnotaus` deshalb `weld`.

Optionen: `--faelle`, `--wdh`, `--seed`, `--vollnotaus-halten`,
`--jog-dauer`, `--ziel-tempo`, `--halt-timeout`, `--sprung`, `--sprung-dauer`.

## Ausgabe

| Datei | Inhalt |
|---|---|
| `wiederholungen.csv` | je Wiederholung: Antwortzeit (ms), netto, bis Topic, bis Taille schlaff, Handgeschwindigkeit, Weg der Hand, „bewegt vor Ausfall“, Fehler |
| `summary.json` | je Fall: Verteilung (n, Median, P95, Max …), Fehler, Wiederholungen ohne Antwort, Anteil über `ee_velocity_limit` |
| `diagramme.pdf` | Boxplots der Antwortzeiten (Whisker = Min/Max), Histogramm Zielsprung |

## Grenzen

- Attrappe: die Zeit enthält ROS-Zustellung im selben Rechner und den
  250-Hz-Takt des `arm_controller`, nicht die Strecke zum Roboter und nicht
  dessen Reaktion. Die Attrappe ist ein einfaches Mischmodell, keine Physik.
- Handy: gemessen ist der gemeinsame Weg ab `/g1pilot/emergency_stop`; die
  Strecke Handy → Bluetooth → Demo-GUI fehlt.
- Voll-Notaus: die Beine (Damp über `loco_client` bzw. `loco_sim`) sind nicht
  Teil der Messung.
- `ausfall_zustand`: der `arm_controller` hat keinen eigenen Wächter für
  ausbleibende Zustandsdaten. Was die Messung als Halt zeigt, ist die
  Schleppfehler-Begrenzung (`max_tracking_error`) bzw. das Fahrtende.
- Sim: `rt/arm_sdk` wird mitgelesen; die Zeit enthält die DDS-Zustellung.
  Kommen Nachrichten gebündelt an, wird der Zeitabstand zweier Kommandos
  winzig und die Geschwindigkeit „je Kommando“ unsinnig groß. Aussagekräftig
  ist dort der Wert über 20 ms (`v_hand_max_20ms_mps`); beide werden ausgegeben.
- Sim: die Taille hält der `arm_controller` dort nicht (`waist_hold` nur
  real), „bis Taille schlaff“ bleibt leer; netto rechnet ab dem Topic
  `/g1pilot/full_emergency_stop`.
- Grenze für den Zielsprung: `ee_velocity_limit` 0,25 m/s (real/Attrappe),
  0,5 m/s (Sim, `bringup_sim`).

## Am echten G1 (nur lesend): Not-Halt während einer Armfahrt

Das Werkzeug `v8_nothalt.py` sendet Befehle und läuft deshalb nur gegen die
Attrappe und in der Sim. Am Roboter misst man den Not-Halt aus einer
V7-Aufzeichnung, die seit PR #70 auch den Not-Halt als Ereignis mitschreibt:

1. `python3 tools/eval/v7_gelenkwinkel_aufzeichnen.py --posen "<Zielpose>" --nachlauf 5`
   (statt `--posen` geht auch `--ablauf "<Ablauf>"`; `--nachlauf 5`, damit das
   Absacken bis zur Ruhe in der Aufzeichnung ist)
2. Die Pose bzw. den Ablauf in der Bedienoberfläche anfahren und **während der
   Bewegung** NOT-HALT drücken (Knopf, Handy oder PS-Taste). Start- und
   Zielpose weit auseinander wählen. G1 am Kran, zweite Person mit
   Fernbedienung.
3. Je Aufzeichnung ein Not-Halt, 3–5 Wiederholungen, dann

```bash
python3 tools/eval/v8_real_auswerten.py data/eval/v7_gelenkwinkel/<ordner1> <ordner2> ...
```

Am echten G1 hält NOT-HALT die Arme **nicht fest**: `arm_controller` schaltet
sie kraftlos und gedämpft (kp = 0, kd = `estop_arm_kd`), sie sacken unter dem
Eigengewicht ab. Ergebnis je Aufzeichnung deshalb:

| Spalte | Bedeutung |
|---|---|
| `t_antrieb_aus_ms` | Not-Halt-Nachricht → erster Befehl auf `rt/arm_sdk` mit kp = 0 an allen Armgelenken |
| `t_zielbewegung_endet_ms` | Not-Halt → Hand kommt dem Ziel der laufenden Fahrt am nächsten (danach sackt sie ab) |
| `nachlauf_ziel_mm` / `_rad` | so viel näher kam die Hand (bzw. die Gelenkstellung) dem Ziel nach dem Not-Halt |
| `absacken_mm` | größter Weg der Hand nach dem Not-Halt |
| `t_hand_ruhe_ms` | Not-Halt → Hand langsamer als 10 mm/s (über 0,1 s gemittelt) für 0,2 s |
| `t_arm_steht_ms` | alle Gelenke \|dq\| < 0,02 rad/s für 0,2 s (oft leer, die Gelenke kriechen lange) |
| `v_vorher_rad_s`, `in_bewegung` | Arm fuhr wirklich (sonst Lauf wiederholen, zählt nicht in die Statistik) |

Ziel der Fahrt ist die letzte angefahrene Pose vor dem Not-Halt (Gelenkwerte
aus `summary.json` der Aufzeichnung). Die Aufzeichnungen werden unverändert in
den Ausgabeordner kopiert.

## Handy-Weg (Bluetooth) im Messmodus

Wie lange braucht der NOT-HALT vom Handy, und was davon kostet Bluetooth?
Die Handy-Seite hat dafür einen Messmodus: **https://nilsmeier1812.github.io/G1/?mess**
(ab Handy-Seite v12, Vorrang ab v13; am Handy einmal »Aktualisieren«). Ohne `?mess` verhält sie
sich wie bisher.

Im Messmodus trägt jede Nachricht Handy-Zeitstempel (Klick, Sendebeginn,
Bestätigung des Schreibens, Antwort), der PC schreibt seine Empfangszeit und
beim NOT-HALT Ausführung und Senden des Topics nach
`data/eval/v8_handy/<start>/empfang.csv` (nur wenn Messwerte kommen). Unten
auf der Handy-Seite stehen die letzten fünf Drücke (nur Handy-Uhr).
Beim ersten Messwert schreibt die Bedienoberfläche den Pfad ins Log
(`[Handy-Messmodus] Zeitprotokoll: …`). Bis Stand `6d519dc` landete die Datei im
Container unter `/ros2_ws/build/…` und ging mit dem Container verloren; seit v13
liegt sie im gemounteten Ordner `~/G1/g1pilot/data/eval/v8_handy/`.

**Vorrang des NOT-HALTs (ab Handy-Seite v13).** Web Bluetooth erlaubt nur einen
GATT-Vorgang gleichzeitig, die Seite reiht deshalb alle Vorgänge in eine
Warteschlange (Statuslesen in mehreren Seiten, Herzschlag, Befehle). Bis v12 stellte
sich der NOT-HALT hinten an und wartete am echten G1 280–660 ms („Klick→Senden“,
07.12.2026). Seit v13 stellt er sich vorne an, und ein laufendes Statuslesen bricht
nach der aktuellen Seite ab: Er wartet höchstens noch den einen laufenden Vorgang ab
(Test `test_phone_estop_vorrang`).

Ablauf: Roboter wie für V8 real vorbereiten (oder Sim), Handy im Messmodus
verbinden und Bedienung übernehmen, NOT-HALT drücken, quittieren, wieder
übernehmen, 10–20 Mal. Parallel kann V7 aufzeichnen (dann auch der Weg bis
zum kraftlosen Antrieb). Auswerten:

```bash
python3 tools/eval/v8_handy_auswerten.py data/eval/v8_handy/<start>/empfang.csv [--antrieb-ms 96]
```

| Spalte | Bedeutung | Uhr |
|---|---|---|
| `handy_warten_ms` | Klick → Schreiben beginnt (Warteschlange der Seite, Signieren) | Handy |
| `ble_schreiben_ms` | Schreiben → Bestätigung zurück (Bluetooth hin und zurück) | Handy |
| `ble_hin_ms` ± `ble_hin_unsicher_ms` | Schreiben → Empfang am PC (eine Richtung) | beide, Versatz eingegrenzt |
| `pc_warten_ms` | Empfang → Ausführung (Handy-Befehle im 50-ms-Takt) | PC |
| `pc_senden_ms` | Ausführung → Topic gesendet | PC |
| `klick_bis_topic_ms` | Summe der vier Teile | – |
| `klick_bis_antwort_ms` | Klick → Antwort am Handy | Handy |

Der Uhrversatz Handy/PC wird aus allen Nachrichten ±10 s um den Druck
eingegrenzt (Herzschlag 5 Hz): der PC empfängt jede Zeile nach Schreibbeginn
und vor der Bestätigung (BlueZ bestätigt erst, wenn der Empfang verarbeitet
ist). Sicher gilt `ble_hin_ms` ≤ `ble_schreiben_ms`, auch ohne Versatz.
