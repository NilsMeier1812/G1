#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
v5_fortbewegung.py -- V5: Fortbewegung, Verhaeltnis erreichte / vorgegebene
Geschwindigkeit (K4.3), Wechsel Gehen <-> Stehen, seitliche Stoesse.

Drei Wege, dieselbe Auswertung und dieselben Dateien:

  headless  Nachbau der Sim OHNE ROS/DDS (MuJoCo + DERSELBE Regler-Code wie
            loco_sim, ueber test_agile_walk_sim.run). Laeuft ohne Container,
            z. B. in der Cloud. Kein Ersatz fuer die echte Sim: Bridge, DDS und
            Lockstep sind nachgebildet, nicht dieselben Prozesse.
  sim       laufender Sim-Stack (nur Simulation, das Werkzeug SENDET Befehle):
            START WALKING, dann die Folge auf /g1pilot/loco_cmd_vel; gemessen
            wird rt/sportmodestate (MuJoCo-Ground-Truth der Bridge). Stoesse
            ueber den PUSH-Port der Bridge (UDP, Richtung dort zufaellig).
  real      NUR AUSWERTUNG einer Aufzeichnung von walk_diag (real nur lesend):
            Nils faehrt die Folge mit dem Controller, walk_diag zeichnet
            Befehl und Odometrie auf, dieses Werkzeug wertet sie gleich aus.

Folge (Standard, Sollwerte wie die Obergrenzen des Onboard-Reglers):
  stehen 3 s | vor 0,4 m/s 6 s | halt 3 s | seitlich 0,3 m/s 6 s | halt 3 s |
  drehen 0,4 rad/s 6 s | halt 3 s
Je Abschnitt zaehlt der eingeschwungene Teil (ab --einschwing s nach dem
Wechsel). Verhaeltnis = Mittel(Ist) / Soll auf der vorgegebenen Achse.

Rohdaten werden IMMER gespeichert (auch bei Strg+C):
  verlauf.csv     jede Probe (Zeit, Regler-Modus, Soll, Ist vx/vy/wz, Hoehe, Neigung)
  abschnitte.csv  je Lauf und Abschnitt Soll, Ist, Verhaeltnis, Querfehler
  stoesse.csv     je Stoss Zeitpunkt, Kraft, Richtung, Sturz ja/nein, Abfangen
  summary.json    Verteilung je Policy und Achse

Aufruf:
  python3 tools/eval/v5_fortbewegung.py headless [--policy ...] [--wdh 10] [--stoesse 10]
  python3 tools/eval/v5_fortbewegung.py sim --policy-name g1_wholebody [--wdh 10]
  python3 tools/eval/v5_fortbewegung.py real diag_logs/<datei>.csv [...]
"""
import argparse
import math
import os
import socket
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval_common as ec  # noqa: E402

VERSUCH = "v5_fortbewegung"
POLICIES = ("g1_wholebody", "agile_velocity_g1", "agile_velocity_height_g1")
# (Name, Modus, vx, vy, wz, Dauer s); Modus "stand" = PD-Stand, "walk" = Policy
FOLGE = [
    ("stehen", "stand", 0.0, 0.0, 0.0, 3.0),
    ("vor", "walk", 0.4, 0.0, 0.0, 6.0),
    ("halt1", "walk", 0.0, 0.0, 0.0, 3.0),
    ("seitlich", "walk", 0.0, 0.3, 0.0, 6.0),
    ("halt2", "walk", 0.0, 0.0, 0.0, 3.0),
    ("drehen", "walk", 0.0, 0.0, 0.4, 6.0),
    ("halt3", "walk", 0.0, 0.0, 0.0, 3.0),
]
ACHSE = {"vor": "vx", "seitlich": "vy", "drehen": "wz"}
VERLAUF_COLS = ["policy", "wdh", "t_s", "abschnitt", "modus", "soll_vx", "soll_vy", "soll_wz",
                "ist_vx", "ist_vy", "ist_wz", "hoehe_m", "neigung"]


def parse_folge(text):
    """'vor:0.4,0,0:6;halt:0,0,0:3' -> FOLGE-Format (alles 'walk' ausser 'stehen')."""
    out = []
    for part in text.split(";"):
        name, vel, dur = part.split(":")
        vx, vy, wz = (float(x) for x in vel.split(","))
        out.append((name, "stand" if name.startswith("stehen") else "walk", vx, vy, wz, float(dur)))
    return out


def folge_at(folge, t):
    t0 = 0.0
    for seg in folge:
        if t < t0 + seg[5]:
            return seg, t0
        t0 += seg[5]
    return None, t0


def folge_dauer(folge):
    return sum(s[5] for s in folge)


def auswerten(verlauf, folge, einschwing):
    """verlauf: Liste von Dicts (VERLAUF_COLS) eines Laufs -> Abschnittszeilen."""
    rows, t0 = [], 0.0
    for name, modus, vx, vy, wz, dur in folge:
        w = [r for r in verlauf if t0 + einschwing <= r["t_s"] < t0 + dur and r["ist_vx"] is not None]
        soll = {"vx": vx, "vy": vy, "wz": wz}
        row = {"abschnitt": name, "t0_s": t0, "dauer_s": dur, "proben": len(w),
               "soll_vx": vx, "soll_vy": vy, "soll_wz": wz}
        for ax in ("vx", "vy", "wz"):
            row[f"ist_{ax}"] = (sum(r[f"ist_{ax}"] for r in w) / len(w)) if w else None
        ax = ACHSE.get(name) or next((a for a in ("vx", "vy", "wz") if abs(soll[a]) > 1e-9), None)
        row["achse"] = ax or ""
        if ax and w and abs(soll[ax]) > 1e-9:
            row["verhaeltnis"] = row[f"ist_{ax}"] / soll[ax]
            quer = [a for a in ("vx", "vy") if a != ax and ax != "wz"]
            row["querfehler"] = max((abs(row[f"ist_{a}"]) for a in quer), default=None)
        else:
            row["verhaeltnis"] = None
            row["querfehler"] = None
        rows.append(row)
        t0 += dur
    return rows


def zusammenfassen(abschn_rows):
    out = {}
    for r in abschn_rows:
        if r.get("verhaeltnis") is None:
            continue
        out.setdefault(r["policy"], {}).setdefault(r["abschnitt"], []).append(r["verhaeltnis"])
    return {p: {a: ec.describe(v) for a, v in d.items()} for p, d in out.items()}


class Rohdaten:
    """Schreibt Rohdaten zeilenweise sofort mit (kein Verlust bei Abbruch)."""

    def __init__(self, run):
        import csv
        self.run = run
        self.f = open(run.path("verlauf.csv"), "w", newline="", encoding="utf-8")
        for line in run.header_lines("jede Probe des Laufs (Rohdaten, ungeglaettet)"):
            self.f.write(line + "\n")
        self.w = csv.writer(self.f)
        self.w.writerow(VERLAUF_COLS)
        run.files.append("verlauf.csv")
        self.n = 0

    def add(self, row):
        self.w.writerow([ec._fmt(row.get(c)) for c in VERLAUF_COLS])
        self.n += 1
        if self.n % 200 == 0:
            self.f.flush()

    def close(self):
        self.f.flush()
        self.f.close()


# ══════════════════════════════════════════════════════════════════════
# headless: MuJoCo-Nachbau mit dem Regler-Code von loco_sim
# ══════════════════════════════════════════════════════════════════════
def _headless_env():
    pkg = ec.PKG_ROOT
    sys.path.insert(0, pkg)
    import test_agile_walk_sim as tw
    from g1pilot.navigation.walk_policy import load_walk_policy
    return tw, load_walk_policy


def headless(a):
    tw, load_walk_policy = _headless_env()
    import numpy as np
    folge = parse_folge(a.folge) if a.folge else FOLGE
    scene = os.path.join(tw.G1_DIR, a.szene)
    run = ec.Run("v5_fortbewegung.py", VERSUCH, "Simulation (headless Nachbau ohne ROS/DDS)",
                 {"weg": "headless", "policies": a.policy, "wdh": a.wdh, "stoesse": a.stoesse,
                  "stoss_kraft_n": a.stoss_kraft, "stoss_dauer_s": a.stoss_dauer,
                  "einschwing_s": a.einschwing, "folge": folge, "szene": a.szene,
                  "rausch_seed": a.seed, "anfangsrauschen_rad": a.rauschen}, out_root=a.out)
    roh = Rohdaten(run)
    abschn, stoss_rows, summary = [], [], {"weg": "headless", "policies": {}}
    rng = np.random.default_rng(a.seed)
    abgebrochen = False
    try:
        for pname in a.policy:
            pol = load_walk_policy(os.path.join(ec.PKG_ROOT, "policies", pname))
            rname = pol.rescue_policy_name or pname
            rpol = pol if rname == pname else load_walk_policy(
                os.path.join(ec.PKG_ROOT, "policies", rname))
            arms = (lambda t: tw.ARMS_WALK)
            print(f"[v5] {pname}: {a.wdh} Laeufe der Folge ({folge_dauer(folge):.0f} s) ...", flush=True)
            stuerze = 0
            for k in range(a.wdh):
                pol.reset()
                noise = rng.normal(0.0, a.rauschen, 12) if a.rauschen > 0 else None
                sched = _sched(folge)
                fall, log, res = _run_noisy(tw, pol, rpol, scene, sched, folge_dauer(folge), arms, noise)
                stuerze += fall is not None
                verlauf = []
                for r in log:
                    seg, _ = folge_at(folge, r["t"])
                    row = {"policy": pname, "wdh": k + 1, "t_s": r["t"],
                           "abschnitt": seg[0] if seg else "", "modus": r["mode"],
                           "soll_vx": float(r["cmd"][0]), "soll_vy": float(r["cmd"][1]),
                           "soll_wz": float(r["cmd"][2]), "ist_vx": float(r["v_b"][0]),
                           "ist_vy": float(r["v_b"][1]), "ist_wz": r["wz"], "hoehe_m": r["z"],
                           "neigung": math.hypot(r["grav"][0], r["grav"][1])}
                    roh.add(row)
                    verlauf.append(row)
                for row in auswerten(verlauf, folge, a.einschwing):
                    row.update({"policy": pname, "wdh": k + 1, "sturz_t_s": fall,
                                "abgefangen": len(res)})
                    abschn.append(row)
            summary["policies"].setdefault(pname, {})["stuerze_folge"] = f"{stuerze}/{a.wdh}"
            # Stoesse beim Gehen geradeaus (seitlich, links/rechts im Wechsel,
            # Zeitpunkt ueber eine Schrittperiode verteilt)
            gehalten = 0
            for k in range(a.stoesse):
                pol.reset()
                t_p = 4.0 + 0.8 * k / max(1, a.stoesse)
                sgn = 1.0 if k % 2 == 0 else -1.0
                fy = sgn * a.stoss_kraft
                sched = (lambda t: ("walk", [0.4, 0.0, 0.0]))
                fall, log, res = tw.run(pol, scene, sched, t_p + 5.0, arms,
                                        push=(t_p, 0.0, fy, a.stoss_dauer), rescue_policy=rpol)
                for r in log:
                    roh.add({"policy": pname, "wdh": f"stoss{k + 1}", "t_s": r["t"],
                             "abschnitt": "stoss", "modus": r["mode"],
                             "soll_vx": float(r["cmd"][0]), "soll_vy": float(r["cmd"][1]),
                             "soll_wz": float(r["cmd"][2]), "ist_vx": float(r["v_b"][0]),
                             "ist_vy": float(r["v_b"][1]), "ist_wz": r["wz"], "hoehe_m": r["z"],
                             "neigung": math.hypot(r["grav"][0], r["grav"][1])})
                ok = fall is None
                gehalten += ok
                stoss_rows.append({"policy": pname, "nr": k + 1, "t_stoss_s": t_p,
                                   "kraft_n": a.stoss_kraft, "richtung": "links" if sgn > 0 else "rechts",
                                   "dauer_s": a.stoss_dauer, "sturz": not ok, "sturz_t_s": fall,
                                   "abgefangen": len(res)})
            summary["policies"][pname]["stoesse_gehalten"] = f"{gehalten}/{a.stoesse}"
            print(f"[v5] {pname}: Stuerze in der Folge {stuerze}/{a.wdh}, "
                  f"Stoesse gehalten {gehalten}/{a.stoesse}", flush=True)
    except KeyboardInterrupt:
        abgebrochen = True
        print("[v5] Abbruch durch Bediener: speichere, was bis hierher gemessen ist.", flush=True)
    return _schreiben(run, roh, abschn, stoss_rows, summary, abgebrochen)


def _sched(folge):
    def sched(t):
        seg, _ = folge_at(folge, t)
        if seg is None:
            seg = folge[-1]
        return (seg[1], [seg[2], seg[3], seg[4]])
    return sched


def _run_noisy(tw, pol, rpol, scene, sched, t_end, arms, noise):
    """tw.run mit kleinem Rauschen auf der Anfangsstellung der Beine (sonst ist
    der Nachbau deterministisch und alle Wiederholungen sind gleich)."""
    if noise is None:
        return tw.run(pol, scene, sched, t_end, arms, rescue_policy=rpol)
    orig = tw.Sim.reset_stance

    def reset_stance(self, legs, arms_q=tw.ARMS_WALK):
        return orig(self, legs + noise, arms_q)
    tw.Sim.reset_stance = reset_stance
    try:
        return tw.run(pol, scene, sched, t_end, arms, rescue_policy=rpol)
    finally:
        tw.Sim.reset_stance = orig


def _schreiben(run, roh, abschn, stoss_rows, summary, abgebrochen):
    roh.close()
    acols = ["policy", "wdh", "abschnitt", "achse", "t0_s", "dauer_s", "proben", "soll_vx", "soll_vy",
             "soll_wz", "ist_vx", "ist_vy", "ist_wz", "verhaeltnis", "querfehler", "sturz_t_s",
             "abgefangen"]
    run.write_csv("abschnitte.csv", acols, abschn,
                  "je Lauf und Abschnitt: Soll, Mittel Ist (eingeschwungen), Verhaeltnis Ist/Soll")
    if stoss_rows:
        run.write_csv("stoesse.csv", list(stoss_rows[0].keys()), stoss_rows,
                      "je Stoss: Zeitpunkt, Kraft, Richtung, Sturz")
    summary["verhaeltnis"] = zusammenfassen(abschn)
    summary["abgebrochen"] = abgebrochen
    summary["hinweise"] = [
        "Verhaeltnis = Mittel der gemessenen Geschwindigkeit im eingeschwungenen Teil / Sollwert "
        "auf der vorgegebenen Achse (vor: vx, seitlich: vy, drehen: wz).",
        "Rohdaten ungeglaettet in verlauf.csv; keine Ausreisser entfernt.",
    ]
    run.finish(summary)
    for p, d in summary["verhaeltnis"].items():
        print(f"[v5] {p}: " + ", ".join(
            f"{k} {v.get('median', float('nan')):.2f} (n={v.get('n')})" for k, v in d.items()), flush=True)
    return 0


# ══════════════════════════════════════════════════════════════════════
# sim: laufender Stack, sendet die Folge (nur Simulation)
# ══════════════════════════════════════════════════════════════════════
def sim(a):
    import eval_ros as er
    er.assert_sim("v5_fortbewegung sim")
    import rclpy
    from unitree_sdk2py.core.channel import ChannelSubscriber
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
    folge = parse_folge(a.folge) if a.folge else FOLGE
    run = ec.Run("v5_fortbewegung.py", VERSUCH, ec.env_mode(),
                 {"weg": "sim", "policy": a.policy_name, "wdh": a.wdh, "einschwing_s": a.einschwing,
                  "folge": folge, "stoesse": a.stoesse, "stoss_kraft_n": a.stoss_kraft,
                  "push_port": a.push_port}, out_root=a.out)
    roh = Rohdaten(run)
    node = er.make_node("v5_fortbewegung")
    op = er.SimOperator(node)
    tap = er.DdsTap(a.interface)
    lock = threading.Lock()
    state = {"yaw": 0.0, "last": None}

    def on_low(t, msg):
        with lock:
            state["yaw"] = float(msg.imu_state.rpy[2])
            g = msg.imu_state.rpy
            state["tilt"] = math.hypot(float(g[0]), float(g[1]))
    tap.subscribe("rt/lowstate", on_low)
    sub = ChannelSubscriber("rt/sportmodestate", SportModeState_)

    def on_sport(msg):
        with lock:
            yaw = state["yaw"]
            vx_w, vy_w = float(msg.velocity[0]), float(msg.velocity[1])
            c, s = math.cos(yaw), math.sin(yaw)
            state["last"] = (time.monotonic(), c * vx_w + s * vy_w, -s * vx_w + c * vy_w,
                             float(msg.yaw_speed), float(msg.position[2]), state.get("tilt"))
    sub.Init(on_sport, 10)

    abschn, stoss_rows, summary = [], [], {"weg": "sim", "policies": {a.policy_name: {}}}
    abgebrochen = False
    dt = 0.02
    try:
        er.spin_until(node, time.monotonic() + 1.0)
        for k in range(a.wdh):
            print(f"[v5] Lauf {k + 1}/{a.wdh} ...", flush=True)
            op.bool("start_balancing", True)
            er.spin_until(node, time.monotonic() + 2.0)
            verlauf, t_start = [], time.monotonic()
            walking = False
            while True:
                t = time.monotonic() - t_start
                seg, _ = folge_at(folge, t)
                if seg is None:
                    break
                if seg[1] == "walk" and not walking:
                    op.gehen()
                    walking = True
                op.vel(seg[2], seg[3], seg[4])
                rclpy.spin_once(node, timeout_sec=0.0)
                with lock:
                    last = state["last"]
                row = {"policy": a.policy_name, "wdh": k + 1, "t_s": t, "abschnitt": seg[0],
                       "modus": seg[1], "soll_vx": seg[2], "soll_vy": seg[3], "soll_wz": seg[4],
                       "ist_vx": last[1] if last else None, "ist_vy": last[2] if last else None,
                       "ist_wz": last[3] if last else None, "hoehe_m": last[4] if last else None,
                       "neigung": last[5] if last else None}
                roh.add(row)
                verlauf.append(row)
                time.sleep(max(0.0, dt - ((time.monotonic() - t_start) - t)))
            for _ in range(10):
                op.vel(0.0, 0.0, 0.0)
                time.sleep(0.05)
            op.bool("start_balancing", True)
            for row in auswerten(verlauf, folge, a.einschwing):
                row.update({"policy": a.policy_name, "wdh": k + 1})
                abschn.append(row)
            er.spin_until(node, time.monotonic() + a.pause)
        gehalten = 0
        for k in range(a.stoesse):
            op.gehen()
            t0 = time.monotonic()
            while time.monotonic() - t0 < 4.0:
                op.vel(0.4, 0.0, 0.0)
                rclpy.spin_once(node, timeout_sec=0.0)
                time.sleep(dt)
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.sendto(str(a.stoss_kraft).encode(), ("127.0.0.1", a.push_port))
            sock.close()
            t_p = time.monotonic()
            min_h = None
            while time.monotonic() - t_p < 5.0:
                op.vel(0.4, 0.0, 0.0)
                rclpy.spin_once(node, timeout_sec=0.0)
                with lock:
                    last = state["last"]
                if last:
                    min_h = last[4] if min_h is None else min(min_h, last[4])
                    roh.add({"policy": a.policy_name, "wdh": f"stoss{k + 1}",
                             "t_s": time.monotonic() - t0, "abschnitt": "stoss", "modus": "walk",
                             "soll_vx": 0.4, "soll_vy": 0.0, "soll_wz": 0.0, "ist_vx": last[1],
                             "ist_vy": last[2], "ist_wz": last[3], "hoehe_m": last[4],
                             "neigung": last[5]})
                time.sleep(dt)
            sturz = min_h is not None and min_h < a.sturz_hoehe
            gehalten += not sturz
            stoss_rows.append({"policy": a.policy_name, "nr": k + 1, "kraft_n": a.stoss_kraft,
                               "richtung": "zufaellig (Bridge)", "min_hoehe_m": min_h, "sturz": sturz})
            for _ in range(10):
                op.vel(0.0, 0.0, 0.0)
                time.sleep(0.05)
            if sturz:
                print("[v5] Sturz nach Stoss: Roboter in der Sim zuruecksetzen, dann Enter.", flush=True)
                input()
        if a.stoesse:
            summary["policies"][a.policy_name]["stoesse_gehalten"] = f"{gehalten}/{a.stoesse}"
    except KeyboardInterrupt:
        abgebrochen = True
        print("[v5] Abbruch durch Bediener: speichere, was bis hierher gemessen ist.", flush=True)
    finally:
        try:
            for _ in range(10):
                op.vel(0.0, 0.0, 0.0)
                time.sleep(0.05)
        except Exception:
            pass
        tap.close()
    return _schreiben(run, roh, abschn, stoss_rows, summary, abgebrochen)


# ══════════════════════════════════════════════════════════════════════
# real: Aufzeichnung von walk_diag auswerten (real nur lesend)
# ══════════════════════════════════════════════════════════════════════
def real(a):
    import shutil
    sys.path.insert(0, ec.PKG_ROOT)
    from g1pilot.tools import walk_diag as wd
    run = ec.Run("v5_fortbewegung.py", VERSUCH, "Realbetrieb (Auswertung walk_diag)",
                 {"weg": "real", "dateien": a.csv, "einschwing_s": a.einschwing,
                  "min_abschnitt_s": a.min_abschnitt}, out_root=a.out)
    roh = Rohdaten(run)
    abschn = []
    for k, path in enumerate(a.csv):
        # Rohaufnahme unveraendert mitkopieren
        for ext in (".csv", ".json"):
            src = os.path.splitext(path)[0] + ext
            if os.path.exists(src):
                dst = f"walk_diag_{k + 1}_{os.path.basename(src)}"
                shutil.copy2(src, run.path(dst))
                run.files.append(dst)
        rows, meta = wd.load_csv(path)
        scale = {"vx": meta.get("max_vx", 0.4), "vy": meta.get("max_vy", 0.3),
                 "wz": meta.get("max_vyaw", 0.4)}
        t_first = wd._f(rows[0], "t") if rows else 0.0
        for r in rows:
            g = lambda key: wd._f(r, key)  # noqa: E731
            roh.add({"policy": "onboard", "wdh": k + 1, "t_s": (g("t") or 0.0) - (t_first or 0.0),
                     "abschnitt": wd.classify(r) or "", "modus": g("fsm"),
                     "soll_vx": None if g("cmd_vx") is None else g("cmd_vx") * scale["vx"],
                     "soll_vy": None if g("cmd_vy") is None else g("cmd_vy") * scale["vy"],
                     "soll_wz": None if g("cmd_wz") is None else g("cmd_wz") * scale["wz"],
                     "ist_vx": g("odom_vx"), "ist_vy": g("odom_vy"), "ist_wz": g("odom_wz"),
                     "hoehe_m": None, "neigung": None})
        for seg in wd.segments(rows, min_s=a.min_abschnitt):
            srows = [r for r in seg["rows"] if (wd._f(r, "t") or 0) >= seg["t0"] + a.einschwing]
            if not srows:
                continue
            kind = seg["kind"]
            ax = None if kind == "stand" else kind[1:]
            soll = {x: (wd._mean(wd._f(r, f"cmd_{x}") for r in srows) or 0.0) * scale[x]
                    for x in ("vx", "vy", "wz")}
            ist = {x: wd._mean(wd._f(r, f"odom_{x}") for r in srows) for x in ("vx", "vy", "wz")}
            row = {"policy": "onboard", "wdh": k + 1, "abschnitt": kind, "achse": ax or "",
                   "t0_s": seg["t0"] - (t_first or 0.0), "dauer_s": seg["t1"] - seg["t0"],
                   "proben": len(srows)}
            for x in ("vx", "vy", "wz"):
                row[f"soll_{x}"], row[f"ist_{x}"] = soll[x], ist[x]
            if ax and ist[ax] is not None and abs(soll[ax]) > 1e-9:
                row["verhaeltnis"] = ist[ax] / soll[ax]
                quer = [x for x in ("vx", "vy") if x != ax and ax != "wz"]
                row["querfehler"] = max((abs(ist[x]) for x in quer if ist[x] is not None), default=None)
            abschn.append(row)
    summary = {"weg": "real", "policies": {"onboard": {}},
               "hinweis_odometrie": "Ist-Werte aus der Odometrie des G1 (rt/odommodestate o. ae.), "
                                    "nicht extern gemessen."}
    if not any(r.get("ist_vx") is not None for r in abschn):
        summary["warnung"] = "keine Odometrie in der Aufzeichnung: Verhaeltnis nicht bestimmbar"
    return _schreiben(run, roh, abschn, [], summary, False)


def main(argv=None):
    ap = argparse.ArgumentParser(description="V5: Fortbewegung (Verhaeltnis Ist/Soll, Stoesse).")
    sp = ap.add_subparsers(dest="weg", required=True)
    for name in ("headless", "sim", "real"):
        p = sp.add_parser(name)
        p.add_argument("--einschwing", type=float, default=2.0,
                       help="so viele s nach jedem Wechsel nicht mitzaehlen (Default 2)")
        if name != "real":
            p.add_argument("--wdh", type=int, default=10, help="Laeufe der Folge (Default 10)")
            p.add_argument("--folge", default="",
                           help="eigene Folge 'name:vx,vy,wz:dauer;...' (Name 'stehen...' = PD-Stand)")
            p.add_argument("--stoesse", type=int, default=10, help="seitliche Stoesse beim Gehen")
            p.add_argument("--stoss-kraft", type=float, default=150.0, help="Kraft je Stoss [N]")
        ec.add_common_args(p, VERSUCH)
    h = sp.choices["headless"]
    h.add_argument("--policy", nargs="+", default=list(POLICIES), help="Policies (Ordner unter policies/)")
    h.add_argument("--szene", default="scene.xml", help="Szene im g1-Ordner (Default Rubber-Haende)")
    h.add_argument("--stoss-dauer", type=float, default=0.12, help="Stossdauer [s] wie PUSH_DURATION_S")
    h.add_argument("--rauschen", type=float, default=0.01,
                   help="Std. des Rauschens auf der Anfangsstellung der Beine [rad] (0 = deterministisch)")
    h.add_argument("--seed", type=int, default=12345)
    s = sp.choices["sim"]
    s.add_argument("--policy-name", default=os.getenv("G1_WALK_POLICY", "g1_wholebody"),
                   help="nur zur Beschriftung: die Policy waehlt start.sh (G1_WALK_POLICY)")
    s.add_argument("--interface", default="lo")
    s.add_argument("--pause", type=float, default=3.0, help="Pause zwischen Laeufen [s]")
    s.add_argument("--push-port", type=int, default=47900)
    s.add_argument("--sturz-hoehe", type=float, default=0.45, help="Becken unter dieser Hoehe = Sturz [m]")
    r = sp.choices["real"]
    r.add_argument("csv", nargs="+", help="Aufzeichnung(en) von walk_diag record")
    r.add_argument("--min-abschnitt", type=float, default=3.0, help="kuerzere Abschnitte ignorieren [s]")
    a = ap.parse_args(argv)
    return {"headless": headless, "sim": sim, "real": real}[a.weg](a)


if __name__ == "__main__":
    sys.exit(main())
