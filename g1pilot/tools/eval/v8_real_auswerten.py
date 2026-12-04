#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
v8_real_auswerten.py -- V8 am echten G1: Not-Halt waehrend einer Armfahrt,
ausgewertet aus einer V7-Aufzeichnung (nur lesend, nichts wird gesendet).

Ablauf am Roboter: v7_gelenkwinkel_aufzeichnen.py laufen lassen, Ablauf in der
Bedienoberflaeche starten und WAEHREND einer Bewegung NOT-HALT druecken
(Knopf, Handy oder PS-Taste). Der Rekorder schreibt den Not-Halt als Ereignis
'nothalt' mit; dieses Werkzeug wertet je Aufzeichnung aus:

  t_befehl_steht_ms   Not-Halt -> Soll-Winkel auf rt/arm_sdk aendern sich nicht
                      mehr (alle Gelenke < --eps-soll fuer --halte-s)
  t_arm_steht_ms      Not-Halt -> gemessene Gelenkgeschwindigkeit aller Arm-
                      gelenke < --eps-dq fuer --halte-s (rt/lowstate)
  nachlauf_max_rad    groesster Gelenkweg nach dem Not-Halt (bis Stillstand)
  nachlauf_hand_mm    Weg der Handspitze nach dem Not-Halt (Vorwaertskinematik,
                      ohne pinocchio: leer)
  v_vorher_rad_s      groesste Gelenkgeschwindigkeit kurz vor dem Not-Halt
                      (zeigt, dass der Arm wirklich in Bewegung war)

Zeitbasis: Ankunftszeit in diesem Prozess (monotone Uhr), wie in V7 und V8.

Aufruf:
    python3 tools/eval/v8_real_auswerten.py data/eval/v7_gelenkwinkel/<ordner> [...]
Ausgabe: data/eval/v8_real/<datum-uhrzeit>/ (je Aufzeichnung eine Zeile in
nothalt_real.csv, Verlauf um den Not-Halt in verlauf_um_nothalt.csv, summary.json).
"""
import argparse
import math
import os
import shutil
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval_common as ec  # noqa: E402

VERSUCH = "v8_real"


def _f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def lade(folder):
    _m, icols, ist = ec.read_csv(os.path.join(folder, "ist.csv"))
    _m, scols, soll = ec.read_csv(os.path.join(folder, "soll.csv"))
    _m, _c, ev = ec.read_csv(os.path.join(folder, "ereignisse.csv"))
    qn = [c for c in icols if c.startswith("q_")]
    ist = [{"t": _f(r["t_s"]), "q": [_f(r[c]) for c in qn],
            "dq": [_f(r["dq_" + c[2:]]) for c in qn],
            "waist": [_f(r.get(k)) for k in ("waist_yaw", "waist_roll", "waist_pitch")]} for r in ist]
    soll = [{"t": _f(r["t_s"]), "q": [_f(r[c]) for c in qn]} for r in soll]
    ev = [(_f(r["t_s"]), r["quelle"], r["inhalt"]) for r in ev]
    return qn, ist, soll, ev


def erster_stillstand(rows, t0, wert, eps, halte):
    """Erster Zeitpunkt >= t0, ab dem wert(row) fuer 'halte' s unter eps bleibt."""
    start = None
    for r in rows:
        if r["t"] < t0:
            continue
        v = wert(r)
        if v is None:
            continue
        if v < eps:
            start = r["t"] if start is None else start
            if r["t"] - start >= halte:
                return start
        else:
            start = None
    return None


def auswerten_einer(qn, ist, soll, ev, a, fk=None):
    trig = [e for e in ev if e[1] == a.quelle and e[2] in ("1", "true", "True")]
    if not trig:
        return None, []
    t_n = trig[0][0]
    # Soll: Aenderung zwischen aufeinanderfolgenden Befehlen
    srows = []
    for p, c in zip(soll, soll[1:]):
        if None in p["q"] or None in c["q"]:
            continue
        srows.append({"t": c["t"], "d": max(abs(x - y) for x, y in zip(c["q"], p["q"]))})
    t_cmd = erster_stillstand(srows, t_n, lambda r: r["d"], a.eps_soll, a.halte_s)
    t_arm = erster_stillstand(ist, t_n, lambda r: max(abs(x) for x in r["dq"] if x is not None),
                              a.eps_dq, a.halte_s)
    vor = [r for r in ist if t_n - 0.3 <= r["t"] < t_n]
    v_vor = max((max(abs(x) for x in r["dq"] if x is not None) for r in vor), default=None)
    q_n = next((r for r in ist if r["t"] >= t_n), None)
    t_end = t_arm if t_arm is not None else (ist[-1]["t"] if ist else t_n)
    nach = [r for r in ist if t_n <= r["t"] <= t_end]
    weg = None
    hand = None
    if q_n and nach:
        weg = max(max(abs(x - y) for x, y in zip(r["q"], q_n["q"])) for r in nach)
        if fk is not None:
            try:
                p0 = fk(q_n)
                hand = max(max(math.dist(fk(r)[s], p0[s]) for s in p0) for r in nach) * 1000.0
            except Exception as e:  # noqa: BLE001
                print(f"[v8_real] Vorwaertskinematik fehlgeschlagen: {e}")
    row = {"t_nothalt_s": t_n, "quelle": a.quelle,
           "t_befehl_steht_ms": None if t_cmd is None else (t_cmd - t_n) * 1000.0,
           "t_arm_steht_ms": None if t_arm is None else (t_arm - t_n) * 1000.0,
           "nachlauf_max_rad": weg, "nachlauf_hand_mm": hand, "v_vorher_rad_s": v_vor,
           "in_bewegung": v_vor is not None and v_vor >= a.eps_dq * 3}
    verlauf = []
    for r in ist:
        if t_n - 1.0 <= r["t"] <= t_n + 3.0:
            verlauf.append([round(r["t"] - t_n, 6), "ist"] + r["q"])
    for r in soll:
        if t_n - 1.0 <= r["t"] <= t_n + 3.0:
            verlauf.append([round(r["t"] - t_n, 6), "soll"] + r["q"])
    return row, sorted(verlauf, key=lambda x: (x[0], x[1]))


def make_fk(urdf):
    try:
        import numpy as np
        from v8_nothalt import HandFK
        h = HandFK(urdf)
    except Exception as e:  # noqa: BLE001
        print(f"[v8_real] ohne Vorwaertskinematik ({e})")
        return None

    def fk(r):
        q = np.array(r["q"], float)
        w = np.array([x or 0.0 for x in r["waist"]], float)
        return {s: h.pos(q, s, w) for s in ("left", "right")}
    return fk


def main(argv=None):
    ap = argparse.ArgumentParser(description="V8 real: Not-Halt aus V7-Aufzeichnungen auswerten.")
    ap.add_argument("ordner", nargs="+", help="Ordner von v7_gelenkwinkel_aufzeichnen.py")
    ap.add_argument("--quelle", default="nothalt", choices=["nothalt", "voll_notaus"])
    ap.add_argument("--eps-soll", type=float, default=1e-4, help="Soll steht: Aenderung < eps [rad]")
    ap.add_argument("--eps-dq", type=float, default=0.02, help="Arm steht: |dq| < eps [rad/s]")
    ap.add_argument("--halte-s", type=float, default=0.2, help="so lange unter eps [s]")
    ap.add_argument("--urdf", default=ec.default_urdf())
    ap.add_argument("--no-fk", action="store_true")
    ec.add_common_args(ap, VERSUCH)
    a = ap.parse_args(argv)
    run = ec.Run("v8_real_auswerten.py", VERSUCH, "Realbetrieb (Auswertung V7-Aufzeichnung)",
                 {"ordner": a.ordner, "quelle": a.quelle, "eps_soll_rad": a.eps_soll,
                  "eps_dq_rad_s": a.eps_dq, "halte_s": a.halte_s, "urdf": a.urdf}, out_root=a.out)
    fk = None if a.no_fk else make_fk(a.urdf)
    rows, verlauf_all, qn = [], [], None
    for k, folder in enumerate(a.ordner, 1):
        qn, ist, soll, ev = lade(folder)
        row, verlauf = auswerten_einer(qn, ist, soll, ev, a, fk)
        # Rohdaten der Aufzeichnung unveraendert mitnehmen
        dst = run.path(f"aufzeichnung_{k}")
        shutil.copytree(folder, dst)
        run.files.append(f"aufzeichnung_{k}/")
        if row is None:
            print(f"[v8_real] {folder}: kein Ereignis '{a.quelle}' -> uebersprungen")
            rows.append({"nr": k, "ordner": folder, "hinweis": f"kein {a.quelle} in der Aufzeichnung"})
            continue
        row = {"nr": k, "ordner": folder, **row}
        rows.append(row)
        verlauf_all += [[k] + v for v in verlauf]
        print(f"[v8_real] {k}: Befehl steht nach {row['t_befehl_steht_ms']} ms, Arm steht nach "
              f"{row['t_arm_steht_ms']} ms, Nachlauf {row['nachlauf_max_rad']} rad / "
              f"{row['nachlauf_hand_mm']} mm (v vorher {row['v_vorher_rad_s']} rad/s)")
    cols = ["nr", "ordner", "t_nothalt_s", "quelle", "t_befehl_steht_ms", "t_arm_steht_ms",
            "nachlauf_max_rad", "nachlauf_hand_mm", "v_vorher_rad_s", "in_bewegung", "hinweis"]
    run.write_csv("nothalt_real.csv", cols, rows, "je Aufzeichnung ein Not-Halt")
    if qn:
        run.write_csv("verlauf_um_nothalt.csv", ["nr", "t_rel_s", "art"] + qn, verlauf_all,
                      "Ist und Soll von 1 s vor bis 3 s nach dem Not-Halt (t relativ zum Not-Halt)")
    ok = [r for r in rows if r.get("t_befehl_steht_ms") is not None]
    summary = {"n": len(ok),
               "t_befehl_steht_ms": ec.describe([r["t_befehl_steht_ms"] for r in ok]),
               "t_arm_steht_ms": ec.describe([r["t_arm_steht_ms"] for r in ok
                                               if r["t_arm_steht_ms"] is not None]),
               "nachlauf_hand_mm": ec.describe([r["nachlauf_hand_mm"] for r in ok
                                                 if r["nachlauf_hand_mm"] is not None]),
               "hinweise": ["Zeiten = Ankunft in diesem Prozess; die Taste selbst ist nicht "
                            "zeitgestempelt, gemessen wird ab der Not-Halt-Nachricht.",
                            "in_bewegung = 0: Arm stand schon, Wert nicht aussagekraeftig."]}
    run.finish(summary)
    return 0


if __name__ == "__main__":
    sys.exit(main())
