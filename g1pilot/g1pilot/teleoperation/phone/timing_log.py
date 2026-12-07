#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Zeitprotokoll fuer die Not-Halt-Messung ueber das Handy (V8 Handy).

Aktiv nur, wenn die Handy-Seite im Messmodus laeuft (".../G1/?mess"): dann
traegt jede signierte Nachricht ein Feld "m" mit Handy-Zeitstempeln. Der PC
schreibt dazu je Nachricht seine Empfangszeit und beim NOT-HALT die Zeiten
von Ausfuehrung und Senden des Topics. Ohne "m" wird nichts geschrieben.

Ablage: <g1pilot>/data/eval/v8_handy/<datum-uhrzeit>/empfang.csv
(eine Datei je GUI-Start, angelegt beim ersten Messwert). Auswertung:
tools/eval/v8_handy_auswerten.py.

Zeiten: wall_ms = time.time() (Unix, ms), mono_ms = time.monotonic() (ms).
"""

import csv
import datetime as dt
import json
import os
import threading
import time

# realpath: im Container liegt das Paket per colcon --symlink-install unter /ros2_ws/build/...
# (nicht gemountet, Datei waere mit dem Container weg). Der echte Ort ist die gemountete
# Quelle /ros2_ws/src/g1pilot = ~/G1/g1pilot auf dem Host.
PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", ".."))
COLUMNS = ["art", "c", "typ", "aktion", "id", "rx_wall_ms", "rx_mono_ms",
           "exec_mono_ms", "pub_mono_ms", "m"]


def stamp():
    return time.time() * 1000.0, time.monotonic() * 1000.0


class TimingLog:
    def __init__(self, root=None):
        self.root = root or os.environ.get("G1_EVAL_OUT", "") or os.path.join(PKG_ROOT, "data", "eval")
        self._lock = threading.Lock()
        self._f = None
        self._w = None
        self.path = None

    def _open(self):
        d = os.path.join(self.root, "v8_handy", f"{dt.datetime.now():%Y-%m-%d_%H-%M-%S}")
        os.makedirs(d, exist_ok=True)
        self.path = os.path.join(d, "empfang.csv")
        self._f = open(self.path, "w", newline="", encoding="utf-8")
        print(f"[Handy-Messmodus] Zeitprotokoll: {self.path}", flush=True)
        self._f.write("# werkzeug: g1pilot/teleoperation/phone/timing_log.py (Handy-Messmodus)\n")
        self._f.write(f"# zeitpunkt: {dt.datetime.now().isoformat(timespec='seconds')}\n")
        self._f.write("# datei: je Handy-Nachricht mit m-Feld eine Zeile 'rx'; je NOT-HALT eine Zeile "
                      "'estop' mit Ausfuehrung und Senden. wall = time.time(), mono = time.monotonic()\n")
        self._w = csv.writer(self._f)
        self._w.writerow(COLUMNS)

    def row(self, **kw):
        try:
            with self._lock:
                if self._w is None:
                    self._open()
                if "m" in kw and not isinstance(kw["m"], str):
                    kw["m"] = json.dumps(kw["m"], separators=(",", ":"))
                self._w.writerow([kw.get(k, "") for k in COLUMNS])
                self._f.flush()
        except Exception:  # noqa: BLE001  Messung darf die Bedienung nie stoeren
            pass
