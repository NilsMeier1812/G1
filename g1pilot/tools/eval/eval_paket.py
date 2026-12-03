#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
eval_paket.py -- alle Messdaten in EIN Zip packen (zum Hochladen/Sichern).

Packt g1pilot/data/eval/ (alle Werkzeuge unter tools/eval) und
g1pilot/diag_logs/ (walk_diag-Aufnahmen) unveraendert in
g1pilot/data/eval_paket_<datum-uhrzeit>.zip und listet den Inhalt.
Optional --seit JJJJ-MM-TT: nur Laeufe ab diesem Tag.

Aufruf (Host oder Container):
    python3 tools/eval/eval_paket.py [--seit 2026-12-04]
"""
import argparse
import datetime as dt
import os
import sys
import zipfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval_common as ec  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description="Messdaten in ein Zip packen.")
    ap.add_argument("--seit", default="", help="nur Dateien, die ab diesem Tag geaendert wurden (JJJJ-MM-TT)")
    ap.add_argument("--ziel", default="", help="Zip-Datei (Default g1pilot/data/eval_paket_<zeit>.zip)")
    a = ap.parse_args(argv)
    seit = dt.datetime.strptime(a.seit, "%Y-%m-%d").timestamp() if a.seit else 0.0
    quellen = [os.getenv("G1_EVAL_OUT", "") or ec.DEFAULT_OUT, os.path.join(ec.PKG_ROOT, "diag_logs")]
    ziel = a.ziel or os.path.join(ec.PKG_ROOT, "data",
                                  f"eval_paket_{dt.datetime.now():%Y-%m-%d_%H-%M-%S}.zip")
    n, groesse = 0, 0
    with zipfile.ZipFile(ziel, "w", zipfile.ZIP_DEFLATED) as z:
        for q in quellen:
            if not os.path.isdir(q):
                continue
            base = os.path.dirname(q)
            for root, _dirs, files in os.walk(q):
                for fn in sorted(files):
                    p = os.path.join(root, fn)
                    if os.path.getmtime(p) < seit:
                        continue
                    z.write(p, os.path.relpath(p, base))
                    n += 1
                    groesse += os.path.getsize(p)
    print(f"[eval_paket] {n} Dateien ({groesse / 1e6:.1f} MB unkomprimiert) -> {ziel}")
    return 0 if n else 1


if __name__ == "__main__":
    sys.exit(main())
