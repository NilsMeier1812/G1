# G1-CORVIS — MuJoCo-Simulation & Steuerungsstack für den Unitree G1

G1-CORVIS (Control of Real and Virtual Systems) ist ein ROS-2-Steuerungsstack für den humanoiden Roboter Unitree G1
(29 Freiheitsgrade, optional Inspire-FTP-Hände). Er läuft **unverändert**
sowohl gegen eine MuJoCo-Simulation als auch gegen den echten Roboter — beide
sprechen dieselbe Unitree-DDS-Schnittstelle, sodass derselbe Code in Sim und
Real läuft.

| | |
|---|---|
| Roboter | Unitree G1, 29 DOF, optional Inspire-FTP-Hände |
| Simulator | MuJoCo (Python-Bindings), 1 kHz Physik |
| Middleware | Unitree SDK2 (CycloneDDS) + ROS 2 Humble |
| Laufzeit | Docker-Container, `network_mode: host` |

## Funktionsumfang

- **Arm-Manipulation** — kartesische Zielposen per interaktivem RViz-Marker,
  gelöst über eine Pinocchio-basierte inverse Kinematik, mit
  Kollisionsprüfung und Positionsspeicher.
- **Arm-API** — eine HTTP/JSON-Schnittstelle, über die auch Projekte ohne
  ROS Zielposen einspielen können.
- **Locomotion** — Stehen und Laufen; in der Simulation über einen
  RL-basierten Lauf-Regler plus modellbasierten Stand-Regler, auf echter
  Hardware über Unitrees Onboard-Controller.
- **Bedienung** — Demo-GUI, PS4-/Xbox-Controller für Arme,
  Hände, Hüfte und Gehen, Handy per Bluetooth.
- **Posen und Abläufe** — Armposen speichern und als Ablauf abfahren.
- **Notaus** — NOT-HALT aus GUI, Controller und Handy, Voll-Notaus am
  Controller.
- **Autonome Navigation (nur Simulation)** — Punkt-zu-Punkt-Fahrt mit
  Pfadplanung und Hindernisvermeidung.
- **Inspire-FTP-Hände** — Fingersteuerung mit Kraft- und Tastsinn-Rückmeldung,
  in Simulation und auf echter Hardware.
- **Sim ↔ Real ohne Code-Änderung** — Umschalten allein über
  Umgebungsvariablen.

## Schnellstart

```bash
git clone https://github.com/NilsMeier1812/G1.git
cd G1/corvis
make build-sim
make sim
```

Echter Roboter: Schritt für Schritt vom frischen PC bis zur Demo-GUI in
[corvis/docs/50-A-Echter-Roboter.md](corvis/docs/50-A-Echter-Roboter.md).

Ausführliche Installationsanleitung (Linux, Windows/WSL2, Voraussetzungen):
[corvis/docs/01-A-Installation.md](corvis/docs/01-A-Installation.md).

Nach dem Start öffnet sich ein grafisches Startmenü (`./start.sh`), über das
sich sowohl die Simulation als auch der echte Roboter starten lassen, und
über das die gesamte Dokumentation erreichbar ist (Menüpunkt
„Dokumentation").

## Dokumentation

Die vollständige Dokumentation liegt in [corvis/docs/](corvis/docs/README.md)
und ist nach Gruppen und Themen nummeriert (`GT-X-Name.md`). Zu einem Thema
gibt es eine **Anleitung** (`-A-`) für Anwender und meist ein
**Technik**-Dokument (`-T-`) für Entwickler.

| Gruppe | Themen |
|---|---|
| [0 Einstieg](corvis/docs/0-Einstieg.md) | [Installation](corvis/docs/01-A-Installation.md), [Architektur](corvis/docs/02-T-Architektur.md), [Startmenü](corvis/docs/03-A-Startmenue.md), [Umgebungsvariablen](corvis/docs/04-T-Umgebungsvariablen.md), [Nodes und Topics](corvis/docs/05-T-Nodes-und-Topics.md) |
| [1 Bedienung](corvis/docs/1-Bedienung.md) | [Demo-GUI](corvis/docs/10-A-Demo-GUI.md), [Controller](corvis/docs/11-A-Controller.md), [Handy](corvis/docs/12-A-Handy.md), [Streamdeck](corvis/docs/13-A-Alter-Joystick.md) |
| [2 Arme und Hände](corvis/docs/2-Arme-und-Haende.md) | [Arm-Manipulation](corvis/docs/20-A-Arm-Manipulation.md), [Arm-API](corvis/docs/21-A-Arm-API.md), [Inspire-Hände](corvis/docs/22-A-Inspire-Haende.md), [Posen und Abläufe](corvis/docs/23-A-Posen-und-Ablaeufe.md), [Hüftdrehung](corvis/docs/24-A-Hueftdrehung.md) |
| [3 Fortbewegung](corvis/docs/3-Fortbewegung.md) | [Stehen und Gehen](corvis/docs/30-A-Stehen-und-Gehen.md), [Navigation](corvis/docs/31-A-Navigation.md) |
| [4 Simulation](corvis/docs/4-Simulation.md) | [Simulation](corvis/docs/40-A-Simulation.md) |
| [5 Echter Roboter](corvis/docs/5-Echter-Roboter.md) | [Echter Roboter](corvis/docs/50-A-Echter-Roboter.md), [Notaus](corvis/docs/51-A-Notaus.md) |
| [6 Entwicklung](corvis/docs/6-Entwicklung.md) | [Tests](corvis/docs/60-A-Tests.md), [Werkzeuge](corvis/docs/61-A-Werkzeuge.md) |
| [7 Evaluation](corvis/docs/7-Evaluation.md) | [Code-Vergleich](corvis/docs/70-A-Code-Vergleich-Sim-Real.md), [Echtzeitfaktor](corvis/docs/71-A-Echtzeitfaktor.md), [Gelenkwinkel](corvis/docs/72-A-Gelenkwinkel-Aufzeichnung.md), [Not-Halt-Messung](corvis/docs/73-A-Nothalt-Messung.md), [Armplaner-Messreihe](corvis/docs/74-A-Armplaner-Messreihe.md), [Erweiterungsbeispiel](corvis/docs/75-A-Erweiterungsbeispiel.md), [Fortbewegung](corvis/docs/76-A-Fortbewegung.md), [Protokolle](corvis/docs/77-A-Protokolle.md) |

Verlinkt sind die Anleitungen; das Technik-Dokument zum selben Thema hat
dieselbe Nummer mit `-T-` statt `-A-`. Namensschema und vollständige
Tabelle: [corvis/docs/README.md](corvis/docs/README.md).

## Projektstruktur

```
.
├── corvis/                     ROS-2-Package + Docker/Compose/Makefile (Hauptprojekt)
│   ├── docs/                    vollständige Dokumentation
│   ├── corvis/                 Node-Quellcode (state, manipulation, navigation, teleoperation, utils)
│   ├── launch/                  ROS-2-Launchdateien
│   ├── policies/                RL-Lauf-Policies (ONNX, Sim): g1_wholebody (Standard), agile_velocity_g1, agile_velocity_height_g1
│   └── docker/, docker-compose.yml
├── unitree_mujoco/               MuJoCo-Simulation (Unitree, angepasst)
├── unitree_ros2/                 Unitree-ROS-2-Abhängigkeiten
└── unitree_sdk2_python/          Unitree-SDK (Python-Bindings)
```

Das Repository ist eigenständig (keine Git-Submodule) — alle Abhängigkeiten
liegen mit im Baum.

## Bekannte Einschränkungen

- Der Simulations-Lauf-Regler (`loco_sim`) ist ein reiner Sim-Stellvertreter
  für den Onboard-Regler des echten G1 und nicht für den Realeinsatz gedacht
  — Details in [corvis/docs/30-T-Stehen-und-Gehen.md](corvis/docs/30-T-Stehen-und-Gehen.md).
- Autonome Navigation hat keine Live-Perzeption; Hindernisvermeidung gilt
  nur für die beim Start geladene Umgebung.

## Lizenz

Siehe [corvis/LICENSE](corvis/LICENSE). G1-CORVIS ist aus
[hucebot/g1pilot](https://github.com/hucebot/g1pilot) hervorgegangen, Herkunft und
Fremdbestandteile stehen in [corvis/NOTICE.md](corvis/NOTICE.md).
