#!/usr/bin/env bash
# mittag.sh -- V4 (Echtzeit, Sim) und V8 (Not-Halt gegen die Attrappe)
# unbeaufsichtigt nacheinander, mit einem Aufruf auf dem HOST:
#
#     cd G1/g1pilot && bash tools/eval/mittag.sh
#
# Ablauf:
#   1. bricht ab, wenn der Stack fuer den echten Roboter laeuft
#   2. startet die Sim ohne Startfenster (G1_EVAL_SIM_TIME=1, Basis frei)
#   3. wartet, bis /joint_states kommt, dann V4 im Sim-Container (3 x 10 min)
#   4. faehrt die Sim herunter (V8 soll ohne Fremdlast messen)
#   5. V8 gegen die Attrappe in einem frischen Sim-Container (kein Roboter,
#      keine Sim; die Attrappe ersetzt das Unitree-SDK durch Stubs)
#   6. packt alle Messdaten von heute in data/eval_paket_<zeit>.zip
#
# Alles, was auf dem Bildschirm erscheint, steht auch in
# data/eval/mittag_<zeit>.log. Bricht V4 ab, laeuft V8 trotzdem.
# Optionen per Umgebung: V4_ARGS="--dauer 300"  V8_ARGS="--wdh 50"
# Nur V8 (ohne Sim, ohne V4):  NUR_V8=1 bash tools/eval/mittag.sh
set -u
cd "$(dirname "$0")/../.." || exit 1          # -> g1pilot/

STAMP=$(date +%Y-%m-%d_%H-%M-%S)
mkdir -p data/eval
LOG="data/eval/mittag_${STAMP}.log"
exec > >(tee -a "$LOG") 2>&1

say() { echo -e "\n[mittag $(date +%H:%M:%S)] $*"; }
IN_CONTAINER='source /opt/ros/$ROS_DISTRO/setup.bash && source /ros2_ws/install/setup.bash && cd /ros2_ws/src/g1pilot'

if docker ps --format '{{.Names}}' | grep -q 'g1pilot-real'; then
  say "Der Stack fuer den echten Roboter laeuft noch. Bitte erst beenden, dann neu starten."
  exit 1
fi

aufraeumen() { say "Abbruch: Sim wird beendet."; docker compose --profile sim down --remove-orphans >/dev/null 2>&1; exit 130; }
trap aufraeumen INT TERM

V4_OK=uebersprungen
if [ "${NUR_V8:-0}" != 1 ]; then
# ── 1. Sim starten ───────────────────────────────────────────────────────
say "Starte die Simulation (Basis frei, Messpunkt Sim-Zeit an) ..."
G1_MODE=sim G1_NO_GUI=1 G1_EVAL_SIM_TIME=1 ./start.sh --yes -d
say "Warte, bis die Simulation Daten liefert (max. 5 min) ..."
bereit=0
for _ in $(seq 1 60); do
  if docker compose --profile sim exec -T g1pilot-sim bash -c \
       "$IN_CONTAINER && timeout 5 ros2 topic echo --once /joint_states >/dev/null 2>&1"; then
    bereit=1; break
  fi
  sleep 5
done

# ── 2. V4 ────────────────────────────────────────────────────────────────
V4_OK=nein
if [ "$bereit" = 1 ]; then
  say "Sim bereit. 30 s Einschwingen, dann V4 ..."
  sleep 30
  if docker compose --profile sim exec -T g1pilot-sim bash -c \
       "$IN_CONTAINER && python3 tools/eval/v4_echtzeit.py ${V4_ARGS:-}"; then
    V4_OK=ja
  fi
else
  say "Die Simulation kam nicht hoch, V4 entfaellt. Die Logs: docker compose --profile sim logs"
fi

# ── 3. Sim beenden ───────────────────────────────────────────────────────
say "Beende die Simulation ..."
docker compose --profile sim down --remove-orphans
fi

# ── 4. V8 gegen die Attrappe ─────────────────────────────────────────────
say "V8 gegen die Attrappe ..."
V8_OK=nein
if docker compose --profile sim run --rm --no-deps -T g1pilot-sim bash -c \
     "$IN_CONTAINER && (python3 -c 'import pytest' 2>/dev/null || pip3 install -q pytest) \
      && python3 tools/eval/v8_nothalt.py --ziel attrappe ${V8_ARGS:-}"; then
  V8_OK=ja
fi

# ── 5. Paket ─────────────────────────────────────────────────────────────
say "Packe die Messdaten von heute ..."
python3 tools/eval/eval_paket.py --seit "$(date +%Y-%m-%d)" || true
trap - INT TERM
say "Fertig. V4 erfolgreich: $V4_OK, V8 erfolgreich: $V8_OK. Log: $LOG"
