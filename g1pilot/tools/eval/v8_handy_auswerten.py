#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
v8_handy_auswerten.py -- NOT-HALT ueber das Handy (Bluetooth): Zeiten je Druck
aus dem Messmodus der Handy-Seite (".../G1/?mess") und dem Zeitprotokoll des PCs
(data/eval/v8_handy/<start>/empfang.csv, geschrieben von phone/timing_log.py).

Zwei Uhren: Handy (performance.timeOrigin + now, ms) und PC (time.time, ms).
Je Druck:

  handy_warten_ms     Klick -> Nachricht signiert und Schreiben beginnt
                      (Warteschlange der Seite + Signieren; nur Handy-Uhr)
  ble_schreiben_ms    Schreiben -> Bestaetigung des PCs zurueck (Hin und
                      Rueck ueber Bluetooth; nur Handy-Uhr)
  ble_hin_ms          Schreiben -> Empfang am PC (eine Richtung). Braucht den
                      Uhrversatz; der wird aus allen Nachrichten im Fenster
                      +-- --fenster-s eingegrenzt: der PC empfaengt jede Zeile
                      nach Schreibbeginn (te) und vor der Bestaetigung (tw),
                      also rx - tw <= Versatz <= rx - te. Unsicherheit
                      ble_hin_unsicher_ms = halbe Breite dieses Bereichs.
                      Sicher gilt immer: ble_hin_ms <= ble_schreiben_ms.
  pc_warten_ms        Empfang -> Ausfuehrung in der Bedienoberflaeche
                      (Handy-Befehle werden im 50-ms-Takt abgeholt; PC-Uhr)
  pc_senden_ms        Ausfuehrung -> NOT-HALT-Topic gesendet (PC-Uhr)
  klick_bis_topic_ms  Summe: handy_warten + ble_hin + pc_warten + pc_senden
  klick_bis_antwort_ms  Klick -> Antwort des PCs am Handy (nur Handy-Uhr,
                      enthaelt den Rueckweg ueber Status-Lesen)

Danach folgt die Zeit vom Topic bis zum kraftlosen Antrieb (V8 real:
t_antrieb_aus_ms bzw. V8 Attrappe); --antrieb-ms addiert einen Wert dafuer.

Aufruf:
    python3 tools/eval/v8_handy_auswerten.py data/eval/v8_handy/<start>/empfang.csv [...]
Ausgabe: data/eval/v8_handy_auswertung/<datum-uhrzeit>/ (je Druck eine Zeile
in druecke.csv, Uhrversatz je Nachricht in versatz.csv, Kopien der Rohdaten,
summary.json).
"""
import argparse
import json
import os
import shutil
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval_common as ec  # noqa: E402

VERSUCH = "v8_handy_auswertung"


def _f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def lade(path):
    """-> (nachrichten {n: {...}}, estops [{...}])"""
    _m, _c, rows = ec.read_csv(path)
    msgs, ausf = {}, {}
    for r in rows:
        if r["art"] == "estop":
            ausf[r["id"]] = {"exec": _f(r["exec_mono_ms"]), "pub": _f(r["pub_mono_ms"]),
                             "rx_mono": _f(r["rx_mono_ms"])}
            continue
        try:
            m = json.loads(r["m"])
        except ValueError:
            continue
        n = m.get("n")
        if n is None:
            continue
        e = msgs.setdefault(n, {"n": n})
        e.update(typ=r["typ"], aktion=r["aktion"], id=r["id"], rx=_f(r["rx_wall_ms"]),
                 rx_mono=_f(r["rx_mono_ms"]), ts=m.get("ts"), tc=m.get("tc"))
        p = m.get("prev")
        if isinstance(p, list) and len(p) == 4:
            q = msgs.setdefault(p[0], {"n": p[0]})
            q.update(te=p[2], tw=p[3])
        for rid, t in m.get("res") or []:
            for x in msgs.values():
                if x.get("id") == rid:
                    x["tr"] = t
    estops = [x for x in msgs.values() if x.get("aktion") == "estop"]
    for x in estops:
        x.update(ausf.get(x.get("id"), {}))
    return msgs, sorted(estops, key=lambda x: x["n"])


def versatz(msgs, rx_mitte, fenster_ms):
    """Uhrversatz PC - Handy aus allen vollstaendigen Nachrichten im Fenster."""
    lo, hi, k = None, None, 0
    for x in msgs.values():
        if None in (x.get("rx"), x.get("te"), x.get("tw")) or abs(x["rx"] - rx_mitte) > fenster_ms:
            continue
        a, b = x["rx"] - x["tw"], x["rx"] - x["te"]
        lo = a if lo is None else max(lo, a)
        hi = b if hi is None else min(hi, b)
        k += 1
    return lo, hi, k


def main(argv=None):
    ap = argparse.ArgumentParser(description="NOT-HALT ueber das Handy auswerten (Messmodus).")
    ap.add_argument("dateien", nargs="+", help="empfang.csv aus data/eval/v8_handy/<start>/")
    ap.add_argument("--fenster-s", type=float, default=10.0,
                    help="Nachrichten +- so viele s um den Druck fuer den Uhrversatz")
    ap.add_argument("--antrieb-ms", type=float, default=None,
                    help="Topic -> kraftloser Antrieb (z. B. Median aus V8 real) addieren")
    ec.add_common_args(ap, VERSUCH)
    a = ap.parse_args(argv)
    run = ec.Run("v8_handy_auswerten.py", VERSUCH, ec.MODE_REAL + " (Auswertung Handy-Messmodus)",
                 {"dateien": a.dateien, "fenster_s": a.fenster_s, "antrieb_ms": a.antrieb_ms},
                 out_root=a.out)
    rows, vrows = [], []
    for k, path in enumerate(a.dateien, 1):
        dst = run.path(f"rohdaten_{k}")
        os.makedirs(dst, exist_ok=True)
        shutil.copy2(path, dst)
        run.files.append(f"rohdaten_{k}/")
        msgs, estops = lade(path)
        for x in msgs.values():
            if None not in (x.get("rx"), x.get("te"), x.get("tw")):
                vrows.append([k, x["n"], x.get("typ"), x["rx"] - x["tw"], x["rx"] - x["te"], x["tw"] - x["te"]])
        for e in estops:
            r = {"datei": k, "n": e["n"], "id": e.get("id")}
            d = lambda u, v: None if u is None or v is None else v - u  # noqa: E731
            r["handy_warten_ms"] = d(e.get("tc"), e.get("te"))
            r["ble_schreiben_ms"] = d(e.get("te"), e.get("tw"))
            lo, hi, n_v = versatz(msgs, e["rx"], a.fenster_s * 1000.0) if e.get("rx") else (None, None, 0)
            r["versatz_nachrichten"] = n_v
            if lo is not None and hi is not None and e.get("te") is not None:
                if lo > hi:
                    r["hinweis"] = "Uhrversatz widerspruechlich (Uhr gesprungen?)"
                else:
                    th = (lo + hi) / 2.0
                    r["ble_hin_ms"] = e["rx"] - (e["te"] + th)
                    r["ble_hin_unsicher_ms"] = (hi - lo) / 2.0
            r["pc_warten_ms"] = d(e.get("rx_mono"), e.get("exec"))
            r["pc_senden_ms"] = d(e.get("exec"), e.get("pub"))
            teile = [r.get(x) for x in ("handy_warten_ms", "ble_hin_ms", "pc_warten_ms", "pc_senden_ms")]
            r["klick_bis_topic_ms"] = None if None in teile else sum(teile)
            if r["klick_bis_topic_ms"] is not None and a.antrieb_ms is not None:
                r["klick_bis_antrieb_aus_ms"] = r["klick_bis_topic_ms"] + a.antrieb_ms
            r["klick_bis_antwort_ms"] = d(e.get("tc"), e.get("tr"))
            rows.append(r)
            f = lambda x: "-" if x is None else f"{x:.1f}"  # noqa: E731
            print(f"[v8_handy] Druck {len(rows)}: Handy warten {f(r['handy_warten_ms'])}, BLE hin "
                  f"{f(r.get('ble_hin_ms'))} +- {f(r.get('ble_hin_unsicher_ms'))} (hin+rueck "
                  f"{f(r['ble_schreiben_ms'])}), PC warten {f(r['pc_warten_ms'])}, senden "
                  f"{f(r['pc_senden_ms'])} -> Klick bis Topic {f(r['klick_bis_topic_ms'])} ms")
    cols = ["datei", "n", "id", "handy_warten_ms", "ble_schreiben_ms", "ble_hin_ms", "ble_hin_unsicher_ms",
            "versatz_nachrichten", "pc_warten_ms", "pc_senden_ms", "klick_bis_topic_ms",
            "klick_bis_antrieb_aus_ms", "klick_bis_antwort_ms", "hinweis"]
    run.write_csv("druecke.csv", cols, rows, "je NOT-HALT-Druck am Handy eine Zeile (ms)")
    run.write_csv("versatz.csv", ["datei", "n", "typ", "versatz_min_ms", "versatz_max_ms", "schreiben_ms"],
                  vrows, "je Nachricht: zulaessiger Uhrversatz PC - Handy und Schreibdauer (Hin+Rueck)")
    summary = {"n_druecke": len(rows)}
    for key in cols[3:-1]:
        if key in ("versatz_nachrichten",):
            continue
        summary[key] = ec.describe([r.get(key) for r in rows if r.get(key) is not None])
    summary["ble_schreiben_alle_nachrichten_ms"] = ec.describe([v[5] for v in vrows])
    summary["hinweise"] = [
        "ble_hin_ms braucht den Uhrversatz Handy/PC, eingegrenzt aus allen Nachrichten im Fenster; "
        "sicher gilt ble_hin_ms <= ble_schreiben_ms.",
        "Klick = click-Ereignis der Seite (beim Loslassen, wie der Knopf am PC)."]
    run.finish(summary)
    return 0


if __name__ == "__main__":
    sys.exit(main())
