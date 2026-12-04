# 7 · Evaluation

Messwerkzeuge für die Evaluation (Bachelorarbeit). Die Werkzeuge **messen
nur**, sie ändern das Verhalten des Systems nicht. Am echten G1 sind sie
lesend: sie senden dort keine Befehle an den Roboter.

| Versuch | Werkzeug | Läuft in | Anleitung |
|---|---|---|---|
| **V1** Code-Vergleich Simulation/Realbetrieb | `v1_code_vergleich.py` | offline (Quelltext) | [70-A](70-A-Code-Vergleich-Sim-Real.md) |
| **V2** Funktionsprüfung | `protokoll.py v2` | Sim und realer G1 (nur Protokoll) | [77-A](77-A-Protokolle.md) |
| **V3** Video (Box von A nach B) | `protokoll.py v3` | realer G1 (nur Protokoll) | [77-A](77-A-Protokolle.md) |
| **V4** Echtzeitfaktor und Takttreue | `v4_echtzeit.py` | Sim; real nur passiv | [71-A](71-A-Echtzeitfaktor.md) |
| **V5** Fortbewegung (Ist/Soll, Stöße) | `v5_fortbewegung.py` | headless, Sim; real Auswertung von `walk_diag` | [76-A](76-A-Fortbewegung.md) |
| **V6** Messreihe Armplaner | `v6_armplaner.py` | offline (Planer im eigenen Prozess) | [74-A](74-A-Armplaner-Messreihe.md) |
| **V7** Gelenkwinkel aufzeichnen und vergleichen | `v7_gelenkwinkel_aufzeichnen.py`, `v7_auswerten.py` | Sim und realer G1 (lesend) | [72-A](72-A-Gelenkwinkel-Aufzeichnung.md) |
| **V8** Not-Halt, Ausfall, Zielsprung | `v8_nothalt.py` | Attrappe (FakeG1) und Sim | [73-A](73-A-Nothalt-Messung.md) |
| **V8 real** Not-Halt während einer Armfahrt | `v8_real_auswerten.py` (aus V7-Aufzeichnung) | realer G1 (lesend) | [73-A](73-A-Nothalt-Messung.md#am-echten-g1-nur-lesend-not-halt-während-einer-armfahrt) |
| **V9** Bedienaufwand | `protokoll.py v9` | frischer PC (nur Protokoll) | [77-A](77-A-Protokolle.md) |
| **V11** Neue Aufgabe ohne Codeänderung | `protokoll.py v11 --git-basis <commit>` | Sim und realer G1 | [77-A](77-A-Protokolle.md) |
| Erweiterbarkeit (Beispielprojekt) | `beispiele/arm_winken/` | Sim und realer G1 | [75-A](75-A-Erweiterungsbeispiel.md) |
| **V8 Handy** Not-Halt über Bluetooth | Handy-Seite `?mess` + `v8_handy_auswerten.py` | realer G1 oder Sim | [73-A](73-A-Nothalt-Messung.md#handy-weg-bluetooth-im-messmodus) |
| alle Daten sichern | `eval_paket.py` | Host oder Container | unten |
| V4 + V8 (Attrappe) unbeaufsichtigt nacheinander | `bash tools/eval/mittag.sh` | Host (startet und beendet die Sim selbst) | Kopf des Skripts |

## Gemeinsam für alle Werkzeuge

- Skripte unter `g1pilot/tools/eval/`, Aufruf mit `--help`.
  `v6_armplaner.py` liefert zusätzlich das Kinematikmodell für die
  Handposition in V7 und V8.
- **Rohdaten werden immer gespeichert**, auch bei Abbruch mit Strg+C: jede
  Probe bzw. jeder Schritt steht in einer CSV, die Zusammenfassung daneben.
- Robotermodell (V6, V7, V8): URDF des Hand-Profils `G1_HANDS`, ohne Angabe
  die Standardhand Rubber.
- Ausgabe nach `g1pilot/data/eval/<versuch>/<datum-uhrzeit>/` (anderer Ort:
  `--out <ordner>` oder `G1_EVAL_OUT`). Der Ordner ist in Git ignoriert.
- Rohdaten als CSV, Zusammenfassung als `summary.json`. Jede CSV beginnt mit
  Kopfzeilen `# schluessel: wert`: Werkzeug, Versuch, Zeitpunkt, Git-Commit
  (mit Kennzeichen „geändert“, wenn die Arbeitskopie nicht sauber ist),
  Betriebsart (Simulation / Realbetrieb / Attrappe / offline), Rechner (CPU,
  RAM, GPU, OS, Container ja/nein), Parameter des Laufs, Aufruf. Dieselben
  Angaben stehen in `summary.json` unter `meta`. Ohne `.git` im Container
  liest `eval_common.py` den Commit aus `G1_EVAL_GIT_COMMIT`.
- Werte werden nicht geglättet und keine Ausreißer entfernt; Statistik:
  n, Mittel, Standardabweichung, Min, P5, Median, P95, P99, Max.
- Auswertung einer CSV in eigenen Skripten: `eval_common.read_csv(pfad)`
  liefert Kopf, Spalten und Zeilen.
- Im Container starten: `docker exec -it g1pilot-sim bash`, dann
  `cd /ros2_ws/src/g1pilot && python3 tools/eval/<werkzeug>.py --help`.

## Änderungen am bestehenden Code

Nur ein Messpunkt war unvermeidbar (V4, simulierte Zeit), standardmäßig aus:

- `unitree_mujoco/simulate_python/unitree_sdk2py_bridge.py`: mit
  `G1_EVAL_SIM_TIME=1` schreibt die Bridge die Sim-Zeit in Millisekunden in
  `rt/lowstate.tick`. Ohne die Variable bleibt `tick` wie bisher.
- `g1pilot/docker-compose.yml`: reicht `G1_EVAL_SIM_TIME` (Standard `0`) an
  den Container `mujoco-sim` durch.

Tests der Werkzeuge: `test/test_eval_tools.py`.

Alle Gruppen: [README.md](README.md).

## Daten sichern

Die Ausgabe liegt im gemounteten Ordner `g1pilot/data/eval/` und bleibt
nach dem Beenden der Container erhalten. Alles in ein Zip packen
(inklusive `diag_logs/` von `walk_diag`):

```bash
cd g1pilot && python3 tools/eval/eval_paket.py --seit 2026-12-04
```

Das Zip landet in `g1pilot/data/` und enthält die Ordner unverändert.

