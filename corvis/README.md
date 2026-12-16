# G1-CORVIS

G1-CORVIS (Control of Real and Virtual Systems), ROS-2-Paket `corvis`,
hervorgegangen aus [hucebot/g1pilot](https://github.com/hucebot/g1pilot) (siehe [Herkunft](#herkunft)).

ROS-2-Package für den Unitree G1 (29 DOF). Steuert Arme (Manipulation),
Locomotion, Teleoperation und optionale autonome Navigation — unverändert
gegen eine MuJoCo-Simulation oder den echten Roboter.

Projektüberblick: [../README.md](../README.md). Vollständige Dokumentation:
[docs/README.md](docs/README.md).

## Voraussetzungen

**Docker muss installiert sein**, bevor `make build-sim` funktioniert
(sonst: `make: docker: No such file or directory`). Unter Ubuntu:

```bash
# Docker Engine installieren
curl -fsSL https://get.docker.com | sudo sh

# Docker ohne sudo nutzen (danach neu einloggen oder `newgrp docker`)
sudo usermod -aG docker $USER

# Prüfen
docker --version
docker run hello-world

# Host-Pakete: PyQt6 (grafisches Startmenü von ./start.sh) und venv
# (Umgebungs-Builder / Scene-Editor / Hand-Werkzeuge)
sudo apt install -y python3-pyqt6 libqt6svg6 python3-venv
python3 -c 'import PyQt6.QtWidgets; print("PyQt6 ok")'

# Umgebungs-Builder einrichten (trimesh + vhacdx für build_env_scene.py)
cd ../unitree_mujoco/scene_editor && ./setup.sh && cd -
```

Hinweise:

- Snap-Docker (`sudo snap remove docker`) bitte vorher entfernen — er macht
  häufig Pfad- und Rechteprobleme.
- PyQt6 (`python3-pyqt6`) wird auf dem Host gebraucht, nicht im
  Docker-Image. Fehlt es, sagt `./start.sh` das und startet das Text-Menü
  statt der GUI. Das gilt auch unter WSL2: Das Display kommt dort über
  WSLg, PyQt6 muss aber trotzdem installiert werden.
- Ohne `scene_editor/.venv` mit `trimesh`/`vhacdx` baut `start.sh`
  Umgebungen ohne Fehlermeldung mit groben Kollisionshüllen (Greif-Objekte
  fliegen weg). Nach dem Verschieben des Repos das `.venv` neu anlegen:
  `rm -rf .venv && ./setup.sh`.
- **WSL2 + VPN (z. B. eduVPN):** Kommt WSL nicht ins Internet (`apt` hängt
  bei `Ign:`, `curl` läuft in einen Timeout), Mirrored Networking aktivieren.
  Anleitung: [WSL2-Netzwerk](docs/01-A-Installation.md#wsl2-netzwerk-vpn-uni-wlan-roboter).
- Für GPU-Betrieb zusätzlich das NVIDIA Container Toolkit installieren
  (siehe `docker-compose.nvidia.yml` / `docker-compose.gpu.yml`).

## Schnellstart

```bash
cd corvis
make build-sim
make sim
```

Details, Voraussetzungen und Windows/WSL2-Anleitung:
[docs/01-A-Installation.md](docs/01-A-Installation.md).

Alltäglicher Einstieg ist `./start.sh` — öffnet ein grafisches Startmenü
(Simulation / Echter Roboter / Umgebungen), von
dem aus auch die gesamte Dokumentation erreichbar ist.

## Nodes

| Node | Datei | Aufgabe |
|---|---|---|
| `robot_state` | `corvis/state/robot_state.py` | Roboterzustand → `/joint_states`, `/tf`, IMU, Motor-Telemetrie |
| `arm_controller` | `corvis/manipulation/arm_controller.py` | Arm-IK, Sicherheitsgates, Positionsspeicher |
| `arm_api` | `corvis/manipulation/arm_api.py` | HTTP/JSON-Brücke für externe Projekte |
| `interactive_marker` | `corvis/manipulation/interactive_marker.py` | RViz-Marker für Arm-Zielposen |
| `inspire_hand` | `corvis/manipulation/inspire_ftp/bridge.py` | Inspire-FTP-Hand-Bridge (GUIs + DDS/Modbus) |
| `loco_sim` | `corvis/navigation/loco_sim.py` | Stehen/Laufen in der Simulation |
| `loco_client` | `corvis/navigation/loco_client.py` | Unitree-Onboard-Locomotion (echter Roboter) |
| `dijkstra_planner`, `nav2point`, `create_map` | `corvis/navigation/*.py` | autonome Punkt-zu-Punkt-Navigation (nur Sim) |
| `scene_bridge` | `corvis/navigation/scene_bridge.py` | Umgebungsobjekte (Sim) → `/scene_markers` |
| `joystick`, `joy_mux` | `corvis/teleoperation/*.py` | alter Joystick-Modus (ohne PS4-Schalter), Auto/Manuell-Mux |
| `demo_gui` | `corvis/teleoperation/demo_gui.py` | Demo-GUI (einzige Bedienoberfläche), Handy-Gateway |
| `ps4_joystick`, `ps4_arm_teleop`, `ps4_walk` | `corvis/teleoperation/ps4_*.py` | PS4-/Xbox-Controller: Arme, Hände, Hüfte, Gehen, Notaus |
| `sim_localization`, `joy_to_cmdvel` | `corvis/navigation/*.py` | Navigation in der Sim |
| `dds_check`, `sim_dds_check`, `sim_*` | `corvis/tools/*.py` | Diagnose, siehe [docs/61-A-Werkzeuge.md](docs/61-A-Werkzeuge.md) |

Ausführliche Beschreibung jedes Bereichs in den jeweiligen
`docs/*-T-*.md`-Dokumenten (siehe [docs/README.md](docs/README.md)).

## Konfiguration

Eingestellt wird über Umgebungsvariablen (`docker-compose.yml`, vom
Startmenü gesetzt). Der Sim/Real-Umschalter ist `G1_SIM_MODE` (siehe
`corvis/utils/common.py` und
[docs/02-T-Architektur.md](docs/02-T-Architektur.md)):

| Modus | `G1_SIM_MODE` | Unitree-DDS-Domain | `ROS_DOMAIN_ID` | Interface | Entry Point |
|---|---|---|---|---|---|
| Simulation | `true` | 1 | 0 | `lo` | `bringup_sim.launch.py` |
| Echter Roboter | `false` | 0 | 1 | `${ROBOT_INTERFACE}` | `bringup_real.launch.py` |

## Manueller Betrieb ohne `start.sh`

```bash
colcon build
source install/setup.bash
ros2 launch corvis bringup_sim.launch.py    # bzw. bringup_real.launch.py
```

Empfohlener konsolidierter Docker-Einstiegspunkt:

```bash
# Simulation: MuJoCo-G1 + corvis (robot_state, Arme, RViz, Teleop)
G1_SIM_MODE=true docker compose --profile sim up

# Echter Roboter (Arme + Hände + Unitree-Loco)
ROBOT_INTERFACE=<iface> docker compose --profile real up
```

**Vor dem ersten Start auf echter Hardware:**
[docs/50-A-Echter-Roboter.md](docs/50-A-Echter-Roboter.md) lesen
(Sicherheitscheckliste + Ablauf).

Einzelne Bausteine lassen sich auch getrennt starten, z. B.:

```bash
ros2 launch corvis navigation_launcher.launch.py
ros2 launch corvis manipulation_launcher.launch.py
ros2 launch corvis teleoperation_launcher.launch.py
```

## Contributing

Beiträge sind willkommen: Repository forken, Branch für die Änderung
anlegen, Commits mit aussagekräftigen Nachrichten, Pull Request mit
Beschreibung der Änderung öffnen.

## Herkunft

Das Paket ist aus [hucebot/g1pilot](https://github.com/hucebot/g1pilot)
(HuCeBot, Inria/Loria, Autor Clemente Donoso) hervorgegangen, Stand Oktober/
November 2025. Vom Original sind heute nur noch Teile des Grundgerüsts übrig
(etwa ein Zehntel der Zeilen); welche Dateien das sind, steht in
[NOTICE.md](NOTICE.md).

## Lizenz

BSD-3-Clause. Siehe [LICENSE](LICENSE) und [NOTICE.md](NOTICE.md).
