#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
v8_real_auswerten.py -- V8 am echten G1: Not-Halt waehrend einer Armfahrt,
ausgewertet aus einer V7-Aufzeichnung (nur lesend, nichts wird gesendet).

Ablauf am Roboter: v7_gelenkwinkel_aufzeichnen.py laufen lassen (am besten
mit --nachlauf 5), eine Pose oder einen Ablauf in der Bedienoberflaeche
starten und WAEHREND der Bewegung NOT-HALT druecken (Knopf, Handy oder
PS-Taste). Der Rekorder schreibt den Not-Halt als Ereignis 'nothalt' mit.

Verhalten am echten G1 (arm_controller._on_emergency_stop): NOT-HALT haelt
die Arme NICHT fest, sondern schaltet sie kraftlos und gedaempft (kp = 0,
kd = estop_arm_kd); sie sacken unter dem Eigengewicht ab. Deshalb misst das
Werkzeug je Aufzeichnung:

  t_antrieb_aus_ms         Not-Halt -> erster Befehl auf rt/arm_sdk mit kp = 0
                           an allen Armgelenken (Reaktion der Software)
  t_zielbewegung_endet_ms  Not-Halt -> Arm kommt dem Ziel der laufenden Fahrt
                           am naechsten (danach entfernt er sich bzw. sackt ab)
  nachlauf_ziel_mm/_rad    so viel naeher kam die Hand (Vorwaertskinematik)
                           bzw. die Gelenkstellung dem Ziel nach dem Not-Halt
  absacken_mm              groesster Weg der Hand nach dem Not-Halt (Absacken)
  t_hand_ruhe_ms           Not-Halt -> Hand langsamer als --v-ruhe fuer
                           --halte-s (Arm haengt in Ruhe)
  t_arm_steht_ms           Not-Halt -> alle |dq| < --eps-dq fuer --halte-s
                           (oft leer: Gelenke kriechen beim Absacken lange)
  v_vorher_rad_s           groesste Gelenkgeschwindigkeit 0,3 s vor dem
                           Not-Halt; in_bewegung = 1, wenn der Arm wirklich fuhr

Ziel der laufenden Fahrt = letzte Pose (goto) vor dem Not-Halt, Gelenkwerte
aus summary.json der Aufzeichnung. Ohne pinocchio entfallen die mm-Werte.
Zeitbasis: Ankunftszeit in diesem Prozess (monotone Uhr), wie in V7.

Aufruf:
    python3 tools/eval/v8_real_auswerten.py data/eval/v7_gelenkwinkel/<ordner> [...]
Ausgabe: data/eval/v8_real/<datum-uhrzeit>/ (je Aufzeichnung eine Zeile in
nothalt_real.csv, Verlauf um den Not-Halt in verlauf_um_nothalt.csv, Kopien
der Aufzeichnungen, summary.json).
"""
import argparse
import json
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
    kpn = [c for c in scols if c.startswith("kp_")]
    ist = [{"t": _f(r["t_s"]), "q": [_f(r[c]) for c in qn],
            "dq": [_f(r["dq_" + c[2:]]) for c in qn],
            "waist": [_f(r.get(k)) for k in ("waist_yaw", "waist_roll", "waist_pitch")]} for r in ist]
    soll = [{"t": _f(r["t_s"]), "q": [_f(r[c]) for c in qn],
             "kp": [_f(r[c]) for c in kpn]} for r in soll]
    ev = [(_f(r["t_s"]), r["quelle"], r["inhalt"]) for r in ev]
    posen = {}
    try:
        with open(os.path.join(folder, "summary.json"), encoding="utf-8") as f:
            posen = json.load(f).get("posen") or {}
    except (OSError, ValueError):
        pass
    return qn, ist, soll, ev, posen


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


def ziel_der_fahrt(ev, posen, t_n):
    """Gelenkziel (14 Werte, links+rechts) der letzten Pose vor dem Not-Halt."""
    gotos = [e for e in ev if e[1] == "goto" and e[0] <= t_n]
    if not gotos:
        return None, ""
    name = gotos[-1][2]
    p = posen.get(name) or {}
    if len(p.get("left_arm", [])) != 7 or len(p.get("right_arm", [])) != 7:
        return None, name
    return list(p["left_arm"]) + list(p["right_arm"]), name


def _ms(t, t_n):
    return None if t is None else (t - t_n) * 1000.0


def auswerten_einer(qn, ist, soll, ev, posen, a, fk=None):
    trig = [e for e in ev if e[1] == a.quelle and e[2] in ("1", "true", "True")]
    if not trig:
        return None, []
    t_n = trig[0][0]
    # Software: erster Armbefehl mit kp = 0 an allen Gelenken
    t_aus = next((r["t"] for r in soll if r["t"] >= t_n and r["kp"]
                  and all(k is not None and abs(k) < 1e-9 for k in r["kp"])), None)
    t_arm = erster_stillstand(ist, t_n, lambda r: max(abs(x) for x in r["dq"] if x is not None),
                              a.eps_dq, a.halte_s)
    vor = [r for r in ist if t_n - 0.3 <= r["t"] < t_n]
    v_vor = max((max(abs(x) for x in r["dq"] if x is not None) for r in vor), default=None)
    q_n = next((r for r in ist if r["t"] >= t_n), None)
    nach = [r for r in ist if r["t"] >= t_n]
    ziel, ziel_name = ziel_der_fahrt(ev, posen, t_n)

    # Ausduennen (~ --raster-s), damit die Vorwaertskinematik schnell bleibt
    duenn, t_last = [], -1e9
    for r in nach:
        if r["t"] - t_last >= a.raster_s and None not in r["q"]:
            duenn.append(r)
            t_last = r["t"]
    fenster = [r for r in duenn if r["t"] <= t_n + a.ziel_fenster_s]

    t_ziel = nach_rad = nach_mm = absack = t_ruhe = None
    if ziel is not None and fenster:
        dj = [(r["t"], math.dist(r["q"], ziel)) for r in fenster]
        t_j, d_min = min(dj, key=lambda x: x[1])
        nach_rad = max(0.0, dj[0][1] - d_min)
        t_ziel = t_j
    if fk is not None and duenn:
        try:
            pos = [(r["t"], fk(r)) for r in duenn]
            p0 = pos[0][1]
            absack = max(max(math.dist(p[s], p0[s]) for s in p0) for _t, p in pos) * 1000.0
            if ziel is not None:
                pz = fk({"q": ziel, "waist": q_n["waist"]})
                dh = [(t, max(math.dist(p[s], pz[s]) for s in pz)) for t, p in pos
                      if t <= t_n + a.ziel_fenster_s]
                t_h, h_min = min(dh, key=lambda x: x[1])
                nach_mm = max(0.0, dh[0][1] - h_min) * 1000.0
                t_ziel = t_h                      # Hand ist das anschaulichere Mass
            # Hand in Ruhe: Geschwindigkeit der schnelleren Hand < v_ruhe fuer halte_s
            # Geschwindigkeit ueber 0,1 s gemittelt (Messrauschen der Gelenkwinkel)
            vrows, j = [], 0
            for i, (t0, p0_) in enumerate(pos):
                j = max(j, i)
                while j < len(pos) - 1 and pos[j][0] - t0 < 0.1:
                    j += 1
                t1, p1 = pos[j]
                if t1 - t0 < 0.05:
                    break
                vrows.append({"t": t0, "v": max(math.dist(p1[s], p0_[s]) for s in p1) / (t1 - t0)})
            t_ruhe = erster_stillstand(vrows, t_n, lambda r: r["v"], a.v_ruhe / 1000.0, a.halte_s)
        except Exception as e:  # noqa: BLE001
            print(f"[v8_real] Vorwaertskinematik fehlgeschlagen: {e}")
    row = {"t_nothalt_s": t_n, "quelle": a.quelle, "ziel_pose": ziel_name,
           "t_antrieb_aus_ms": _ms(t_aus, t_n),
           "t_zielbewegung_endet_ms": _ms(t_ziel, t_n),
           "nachlauf_ziel_mm": nach_mm, "nachlauf_ziel_rad": nach_rad,
           "absacken_mm": absack, "t_hand_ruhe_ms": _ms(t_ruhe, t_n),
           "t_arm_steht_ms": _ms(t_arm, t_n), "v_vorher_rad_s": v_vor,
           "in_bewegung": v_vor is not None and v_vor >= a.eps_dq * 3,
           "aufnahme_nach_nothalt_s": (ist[-1]["t"] - t_n) if ist else None}
    verlauf = []
    for r in ist:
        if t_n - 1.0 <= r["t"] <= t_n + a.verlauf_s:
            verlauf.append([round(r["t"] - t_n, 6), "ist"] + r["q"])
    for r in soll:
        if t_n - 1.0 <= r["t"] <= t_n + a.verlauf_s:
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
    ap.add_argument("--eps-dq", type=float, default=0.02, help="Arm steht: |dq| < eps [rad/s]")
    ap.add_argument("--v-ruhe", type=float, default=10.0, help="Hand in Ruhe: < v [mm/s]")
    ap.add_argument("--halte-s", type=float, default=0.2, help="so lange unter der Schwelle [s]")
    ap.add_argument("--ziel-fenster-s", type=float, default=1.5,
                    help="naechste Annaeherung ans Ziel nur so lange nach dem Not-Halt suchen [s]")
    ap.add_argument("--raster-s", type=float, default=0.005, help="Raster fuer Kinematik [s]")
    ap.add_argument("--verlauf-s", type=float, default=5.0, help="Verlauf bis so lange nach dem Not-Halt [s]")
    ap.add_argument("--urdf", default=ec.default_urdf())
    ap.add_argument("--no-fk", action="store_true")
    ec.add_common_args(ap, VERSUCH)
    a = ap.parse_args(argv)
    run = ec.Run("v8_real_auswerten.py", VERSUCH, "Realbetrieb (Auswertung V7-Aufzeichnung)",
                 {"ordner": a.ordner, "quelle": a.quelle, "eps_dq_rad_s": a.eps_dq,
                  "v_ruhe_mm_s": a.v_ruhe, "halte_s": a.halte_s, "ziel_fenster_s": a.ziel_fenster_s,
                  "raster_s": a.raster_s, "urdf": a.urdf}, out_root=a.out)
    fk = None if a.no_fk else make_fk(a.urdf)
    rows, verlauf_all, qn = [], [], None
    for k, folder in enumerate(a.ordner, 1):
        qn, ist, soll, ev, posen = lade(folder)
        row, verlauf = auswerten_einer(qn, ist, soll, ev, posen, a, fk)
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
        f = lambda x, n=0: "-" if x is None else f"{x:.{n}f}"  # noqa: E731
        print(f"[v8_real] {k}: kp=0 nach {f(row['t_antrieb_aus_ms'])} ms, Zielbewegung endet nach "
              f"{f(row['t_zielbewegung_endet_ms'])} ms (Nachlauf {f(row['nachlauf_ziel_mm'], 1)} mm), "
              f"Absacken {f(row['absacken_mm'])} mm, Hand ruht nach {f(row['t_hand_ruhe_ms'])} ms, "
              f"v vorher {f(row['v_vorher_rad_s'], 2)} rad/s"
              + ("" if row["in_bewegung"] else "  <- Arm stand schon, Lauf wiederholen"))
    cols = ["nr", "ordner", "t_nothalt_s", "quelle", "ziel_pose", "t_antrieb_aus_ms",
            "t_zielbewegung_endet_ms", "nachlauf_ziel_mm", "nachlauf_ziel_rad", "absacken_mm",
            "t_hand_ruhe_ms", "t_arm_steht_ms", "v_vorher_rad_s", "in_bewegung",
            "aufnahme_nach_nothalt_s", "hinweis"]
    run.write_csv("nothalt_real.csv", cols, rows, "je Aufzeichnung ein Not-Halt")
    if qn:
        run.write_csv("verlauf_um_nothalt.csv", ["nr", "t_rel_s", "art"] + qn, verlauf_all,
                      "Ist und Soll von 1 s vor bis --verlauf-s nach dem Not-Halt (t relativ zum Not-Halt)")
    ok = [r for r in rows if "t_nothalt_s" in r and r.get("in_bewegung")]
    summary = {"n_auswertbar": len(ok), "n_aufzeichnungen": len(rows)}
    for key in ("t_antrieb_aus_ms", "t_zielbewegung_endet_ms", "nachlauf_ziel_mm", "nachlauf_ziel_rad",
                "absacken_mm", "t_hand_ruhe_ms", "t_arm_steht_ms"):
        summary[key] = ec.describe([r[key] for r in ok if r.get(key) is not None])
    summary["hinweise"] = [
        "Zeiten = Ankunft in diesem Prozess; die Taste selbst ist nicht zeitgestempelt, "
        "gemessen wird ab der Not-Halt-Nachricht.",
        "Am echten G1 schaltet NOT-HALT die Arme kraftlos und gedaempft (kp=0), sie sacken ab; "
        "'Arm steht' wird deshalb oft nicht erreicht.",
        "Statistik nur ueber Laeufe mit in_bewegung = 1."]
    run.finish(summary)
    return 0


if __name__ == "__main__":
    sys.exit(main())
