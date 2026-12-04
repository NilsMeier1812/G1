# V5 Fortbewegung — Anleitung

## Zweck

Vergleicht die erreichte mit der vorgegebenen Geschwindigkeit (Verhältnis
Ist/Soll, K4.3) für vorwärts, seitlich und drehen, prüft den Wechsel
zwischen Gehen und Stehen und zählt, wie viele seitliche Stöße beim Gehen
ohne Sturz gehalten werden.

Standardfolge (Sollwerte wie die Obergrenzen des Onboard-Reglers):

| Abschnitt | Soll | Dauer |
|---|---|---|
| stehen | PD-Stand | 3 s |
| vor | 0,4 m/s | 6 s |
| halt | 0 | 3 s |
| seitlich | 0,3 m/s | 6 s |
| halt | 0 | 3 s |
| drehen | 0,4 rad/s | 6 s |
| halt | 0 | 3 s |

Gewertet wird je Abschnitt der eingeschwungene Teil (Standard: ab 2 s nach
dem Wechsel, `--einschwing`). Eigene Folge: `--folge "vor:0.3,0,0:8;halt:0,0,0:3"`.

## Drei Wege

**headless** (ohne Container, auch in der Cloud): MuJoCo-Nachbau mit
demselben Regler-Code wie `loco_sim` (über `test_agile_walk_sim.run`). Alle
drei Lauf-Policies, je 10 Läufe der Folge (kleines Rauschen auf der
Anfangsstellung, sonst wären alle Läufe gleich) und 10 seitliche Stöße
(150 N, 0,12 s, links/rechts im Wechsel) beim Gehen mit 0,4 m/s.

```bash
cd g1pilot && python3 tools/eval/v5_fortbewegung.py headless
```

**sim** (laufender Sim-Stack, das Werkzeug sendet Befehle): Policy über
`start.sh` wählen, dann im Container

```bash
python3 tools/eval/v5_fortbewegung.py sim --policy-name g1_wholebody --wdh 10 --stoesse 10
```

Gemessen wird `rt/sportmodestate` (Ground-Truth der Bridge). Stöße gehen
über den PUSH-Port der Bridge, ihre Richtung wählt die Bridge zufällig. Nach
einem Sturz fragt das Werkzeug, bis der Roboter zurückgesetzt ist.

**real** (nur Auswertung, am Roboter wird nichts gesendet): Folge mit dem
Controller fahren, Stick jeweils voll in eine Richtung, dazwischen loslassen.
Dabei mit `walk_diag` aufzeichnen (nur lesend):

```bash
docker compose exec g1pilot-real python3 -m g1pilot.tools.walk_diag record <interface> --label v5_lauf1
# danach, je Lauf eine Datei:
python3 tools/eval/v5_fortbewegung.py real diag_logs/<datei>.csv
```

Ist-Werte kommen dort aus der Odometrie des G1, nicht aus einer externen
Messung.

## Ausgabe

`data/eval/v5_fortbewegung/<datum-uhrzeit>/`

| Datei | Inhalt |
|---|---|
| `verlauf.csv` | jede Probe (Rohdaten, sofort geschrieben): Soll, Ist vx/vy/wz, Höhe, Neigung, Regler-Modus |
| `abschnitte.csv` | je Lauf und Abschnitt: Soll, Mittel Ist, Verhältnis, Querfehler |
| `stoesse.csv` | je Stoß: Zeitpunkt, Kraft, Richtung, Sturz |
| `walk_diag_*` | bei `real`: die Originalaufnahme unverändert |
| `summary.json` | Verteilung des Verhältnisses je Policy und Abschnitt |
