# Demo-GUI — Technik

Richtet sich an Entwickler, die die Demo-GUI weiterbauen. Bedienung:
[10-A-Demo-GUI.md](10-A-Demo-GUI.md).

## Grundsatz

Die Logik bleibt in den Ziel-Nodes (`arm_controller`,
`loco_sim`, `loco_client`, Hand-Bridge). Die GUI publiziert auf die
bestehenden Topics und liest Zustände, sie rechnet selbst keine Bewegung.
`DemoNode` erbt die Publisher von `GuiNode` (`gui_base.py`). Das ist der
Rest der früheren Streamdeck-GUI (`ui_interface.py`, 2026-10-30 entfernt);
die Demo-GUI ist seitdem die einzige Bedienoberfläche.

## Beteiligte Dateien

| Datei | Inhalt |
|---|---|
| `corvis/teleoperation/demo_gui.py` | PyQt6-Oberfläche: `DemoNode` (ROS), `WalkPanel`, `ManipPanel` (ARME/HÄNDE), `ArmJogPanel`, `DemoGUI` (Aufbau Kopfleiste / Arbeitsfläche / Seitenleiste / Statusleiste, alle Abläufe und Sicherheitslogik) |
| `corvis/teleoperation/demo_ui.py` | Bausteine ohne ROS (seit 2026-11-17): `ModeTile` (Modus-Umschalter), `Card`, `ResponsiveRow` (Karten neben-/untereinander), `TileGrid` (Raster mit Suche für Abläufe/Stationen), `CurrentStack`, `VerticalRocker`/`HorizontalRocker`, `TempPanel`, `HistoryDialog`, Stil-Helfer; Controller-Ansicht (2026-11-18): `ControllerCard`, `LegendCard`, `QuickGrid`, `default_view` (`G1_DEMO_VIEW`) |
| `corvis/teleoperation/gui_base.py` | Basisklasse `GuiNode` (Publisher), `VirtualJoystick`, Dialoge `PoseSaveDialog` / `PoseLoadDialog` |
| `corvis/teleoperation/hand_panel.py` | Seite HÄNDE (Finger, Kraft, Kraftzonen) über `/corvis/hand_cmd` und `/corvis/hand_status` |
| `corvis/teleoperation/sequence_runner.py` | Ablauf abfahren (Am Stück / Schritt für Schritt), ohne Qt/ROS testbar, siehe [23-T-Posen-und-Ablaeufe.md](23-T-Posen-und-Ablaeufe.md) |
| `corvis/teleoperation/sequence_editor.py` | Fenster „Posen & Abläufe“ |
| `corvis/teleoperation/shared_state.py` | gemeinsamer Bedienzustand mit dem Controller (`/corvis/teleop_state`) |
| `corvis/teleoperation/status_line.py` | Texte für Startleiste, Info-Zeile, Hüfte, Controller-Belegung (ohne Qt/ROS) |
| `corvis/teleoperation/sim_autostart.py` | Sim-Auto-Start GREIFEN mit Quittung |
| `corvis/teleoperation/hand_jog.py` | Jog-Rechnung »Hand bewegen« (gemeinsam mit dem Controller) |
| `corvis/teleoperation/phone/link.py` | Anbindung des Handy-Gateways an die GUI-Methoden, siehe [12-T-Handy.md](12-T-Handy.md) |
| `corvis/utils/g1_temperature.py` | Temperaturen aufbereiten (Gruppen, Schwellen, heißester Motor) |
| `corvis/utils/g1_battery.py` | Akku aufbereiten (`rt/lf/bmsstate`: Ladestand, Spannung, Schwellen) |
| `corvis/utils/push_charge.py` | aufladbarer Schubs (Haltedauer → Kraft), gemeinsam mit `loco_sim` |
| `corvis/utils/window_style.py` | dunkles Fenster-Design, Fenster-Icon und `WM_CLASS` |
| `launch/teleoperation_launcher.launch.py` | startet `demo_gui` |
| `setup.py` | Entry-Point `demo_gui` |

## Topics

| Richtung | Topic | Zweck |
|---|---|---|
| sendet | `/corvis/start_walking`, `/corvis/start_balancing`, `/corvis/arms/enabled` | Modus-Umschalter |
| sendet | `/corvis/start` | Startleiste »Start« / NOT-HALT quittieren |
| sendet | `/corvis/loco_request` | Startleiste Damp / Preparation / Walk (real, `loco_client` prüft erneut) |
| sendet | `/corvis/emergency_stop` | NOT-HALT |
| sendet | `/corvis/loco_cmd_vel` | GEHEN: Knopf und Pfeile, ~30 Hz, außerhalb von GEHEN 0 |
| sendet | `/corvis/auto_enable`, `/corvis/goal` | AUTO NAV, Zur Station |
| sendet | `/corvis/hand_goal/<side>`, `/corvis/arms/home`, `/corvis/pose_store/goto`, `/corvis/pose_store/cancel`, `/corvis/arm_command` | Arme: Jog, Grundstellung, Posen, Abläufe, relative Bewegungen |
| sendet | `/corvis/hand_action/<side>`, `/corvis/hand_cmd` | Hände |
| sendet | `/corvis/waist/center`, `/corvis/waist/yaw_rate` | Knopf Hüfte Mitte, Schieber Hüfte drehen (Rate −1..1 mit ~30 Hz, beim Loslassen 0) |
| sendet | `/corvis/push`, `/corvis/push_charge`, `/corvis/scene_reset` | nur Sim |
| liest | `/corvis/arms/walk_ready`, `/corvis/arms/state`, `/corvis/loco_state` | Moduswechsel bestätigt, Sim-Auto-Start |
| liest | `/corvis/arm_command/status`, `/corvis/pose_store/save/status` | Ablauf-Schritte, Speichern quittiert |
| liest | `/corvis/onboard_state` | Onboard-Modus des echten G1 (Startleiste, Bodenkontakt) |
| liest | `/corvis/temperatures` | Temperatur-Kacheln (real) |
| liest | `/corvis/battery` | Akku-Kachel (real) |
| liest | `/corvis/nav_status` | AUTO-NAV-Zustand |
| liest | `/corvis/waist/state` | Anzeige Hüfte |
| liest | `/corvis/ps4/status`, `/corvis/ps4/walk_status`, `/corvis/ps4/device` | Controller-Anzeige |
| beides | `/corvis/teleop_state` | gemeinsamer Bedienzustand mit dem Controller |
| beides | `/corvis/sequence/next`, `/corvis/sequence/state` | Ablauf »Weiter« (Controller L3) und Zustand |

## Beenden (Sim/Real)

Die GUI beendet den Stack nicht selbst, sondern legt eine Anforderungsdatei
im gemounteten Repo an, die ein Watcher auf dem Host abarbeitet:

| Datei | Watcher | Wirkung |
|---|---|---|
| `.sim_shutdown_request` | `docker/sim_shutdown_watcher.sh` | `docker compose kill` + `down` (sofort) |
| `.real_shutdown_request` | `docker/real_shutdown_watcher.sh` | `docker compose stop` (SIGTERM) + `down`, erst nachdem die Arme abgegeben sind |

Die Watcher starten `./start.sh`, `make sim` und `make real`.

## Tests

| Test | Inhalt |
|---|---|
| `test/test_demo_gui_controller_sync.py` | GUI folgt dem Controller (Kacheln, Auswahl, Tempo), Sim und Real |
| `test/test_demo_gui_fullscreen.py` | Vollbild, Mindestgröße (≤ 700 px hoch, ≤ 1366 px breit), Lage von Vollbild/NOT-HALT/Beenden |
| `test/test_demo_gui_ground_precheck.py` | Bodenkontakt-Vorabprüfung an »Walk« |
| `test/test_demo_gui_jog_hold.py` | »Hand bewegen«: Halte-Ziel beim Loslassen |
| `test/test_demo_gui_real_quit.py` | »Real beenden«: Reihenfolge, Abbruch durch NOT-HALT |
| `test/test_demo_gui_sequences.py` | Abläufe in der GUI |
| `test/test_demo_gui_temperature.py`, `test/test_g1_temperature.py` | Temperatur- und Akku-Kacheln, Aufbereitung Temperaturen |
| `test/test_g1_battery.py` | Aufbereitung Akku (Einheiten, Plausibilität, Schwellen) |
| `test/test_demo_gui_waist.py` | Anzeige Hüfte, Knopf Hüfte Mitte, Schieber Hüfte drehen (Strom, Stopp, nur GREIFEN/ARME) |
| `test/test_demo_gui_controller_view.py` | Ansicht Touch \| Controller: Karten tauschen (Greifen/Gehen), Schnellwahl zeigt Plätze, Klick fährt an, leuchtet live, Belegung je Modus, kein Hüft-Strom, Mindestgröße |
| `test/test_demo_gui_layout.py` | Aufbau: Raster für 20+ Abläufe/Stationen mit Suche, Spalten nach Breite, Verlauf, Seitenleiste Sim/Real |
| `test/test_gui_external_estop.py` | NOT-HALT von außen (Controller) |
| `test/test_status_line.py` | Texte der Info-Zeile |
| `test/test_sim_autostart.py` | Auto-Start mit Quittung |
| `test/test_push_charge.py` | aufladbarer Schubs |

Alle GUI-Tests laufen offscreen (`QT_QPA_PLATFORM=offscreen`), siehe
[60-A-Tests.md](60-A-Tests.md).

## Offene Punkte / nächste Schritte

1. **Echter Zustand statt angenommener Zustand:** `loco_sim` meldet seinen
   Zustand inzwischen auf `/corvis/loco_state` (für den Auto-Start), real
   gibt es `/corvis/onboard_state`. Die Modus-Kacheln selbst werten das noch
   nicht aus, etwa wenn die Sim nach einem Sturz auf DAMP geht.
2. **Pose-Status-Zuordnung:** `pose_store/goto` hat keine Request-ID. Die GUI
   nimmt deshalb den nächsten Endzustand nach dem `accepted` als „ihren“. Mit
   einer ID wie bei der Arm-API wäre das eindeutig.
3. **Sprache:** Labels sind Deutsch. Ein EN-Umschalter wäre für Messen sinnvoll.
4. **Bilder statt Text** auf den Bewegungs-Knöpfen, z. B. ein Vorschaubild je
   Pose im Pose-Store.

Erledigt seit dem Konzept: Vollbild (F11, `G1_GUI_FULLSCREEN`), feste
Navigationsziele (»Zur Station«), Handy-Bedienung, Temperaturanzeige.
