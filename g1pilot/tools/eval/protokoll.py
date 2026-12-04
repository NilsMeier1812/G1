#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
protokoll.py -- Protokoll-Logger fuer die Versuche ohne eigenes Messsignal:
V2 (Funktionspruefung), V9 (Bedienaufwand), V11 (neue Aufgabe), V3 (Video).

Das Werkzeug misst nichts am Roboter und sendet nichts. Es fuehrt durch die
Schritte eines Protokolls, nimmt je Schritt Ergebnis, Zeit und Notiz auf und
schreibt JEDEN Schritt sofort in die CSV (kein Verlust bei Abbruch, Strg+C
oder Absturz). Zeiten: Wanduhr (ISO) und Dauer je Schritt in s.

Eingabe je Schritt:
  Enter       bestanden / erledigt
  n           nicht bestanden (danach Notiz)
  s           uebersprungen (danach Grund)
  z <Zahl>    Zahl erfassen (z. B. Bedienhandlungen), danach Enter
  Text        wird als Notiz an den Schritt gehaengt, Ergebnis = bestanden
  q           Protokoll beenden (bisherige Schritte bleiben gespeichert)

Protokolle (--liste zeigt alle Schritte):
  v2   Funktionspruefung je Grundfaehigkeit (Sim oder Roboter)
  v9   Inbetriebnahme frischer PC bis erste Bewegung (K6.1) und
       Bedienhandlungen bis erste Arm-/Gehbewegung (K6.2), ohne Befehlszeile (K6.3)
  v11  neue Aufgabe einrichten (Zeit K1.3) und ausfuehren (Erfolg je Durchlauf);
       mit --git-basis <commit> zaehlt das Werkzeug am Ende die geaenderten
       Code-Zeilen (K1.2) und speichert den Diff
  v3   Video-Aufnahme: Takes mit Erfolg und Notiz
  frei eigene Schritte: --schritte "A;B;C"

Ausgabe: g1pilot/data/eval/<protokoll>/<datum-uhrzeit>/
  schritte.csv   eine Zeile je Schritt (sofort geschrieben)
  summary.json   Zusammenfassung (bestanden, Summe Zeit, Zahlen)
  git_diff.patch, git_numstat.csv (nur v11 mit --git-basis)

Aufruf:
  python3 tools/eval/protokoll.py v2 --betriebsart sim --durchlauf 1
  python3 tools/eval/protokoll.py v9 --durchlauf 1 --person "Nils"
  python3 tools/eval/protokoll.py v11 --betriebsart real --durchlaeufe 3 --git-basis b58d319
"""
import argparse
import csv
import datetime as dt
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval_common as ec  # noqa: E402

PROTOKOLLE = {
    "v2": [
        ("Verbinden", "Zustand des Roboters in der Bedienoberflaeche sichtbar"),
        ("Arme uebernehmen", "Arme ohne Ruck uebernommen"),
        ("Pose anfahren", "gespeicherte Pose ohne Kollision erreicht"),
        ("Greifen", "Gegenstand gegriffen und gehalten"),
        ("Gehen", "Sollgeschwindigkeit vorwaerts und Drehung umgesetzt"),
        ("Arme zurueckgeben", "Arme in Ausgangslage, Gewicht abgebaut"),
        ("Not-Halt", "Arme halten an, Roboter bleibt stehen (K5.6)"),
        ("Voll-Notaus", "ganzer Roboter gedaempft (real nur am Kran)"),
    ],
    "v9": [
        ("1 System-Pakete", "docs/01-A-Installation.md Schritt 1"),
        ("2 Docker Engine + Compose", "Schritt 2"),
        ("3 Docker ohne sudo", "Schritt 3 (ggf. neu anmelden)"),
        ("4 Repository klonen", "Schritt 4"),
        ("5 Images bauen", "Schritt 5"),
        ("5b Umgebungs-Builder einrichten", "Schritt 5b (falls fuer die erste Bewegung noetig, sonst s)"),
        ("6 Starten bis Bedienoberflaeche offen", "Schritt 6, ./start.sh bzw. Startmenue"),
        ("Erste Bewegung in der Simulation", "ENDE K6.1: erste Bewegung sichtbar"),
        ("Bedienhandlungen bis erste Armbewegung", "K6.2: ab gestarteter Umgebung, mit 'z <Zahl>' die Klicks/Tasten erfassen"),
        ("Bedienhandlungen bis erste Gehbewegung", "K6.2: mit 'z <Zahl>' erfassen"),
        ("Arme ohne Befehlszeile", "K6.3: nur Bedienoberflaeche/Controller? Enter = ja, n = nein"),
        ("Gehen ohne Befehlszeile", "K6.3"),
        ("Posen/Ablauf ohne Befehlszeile", "K6.3"),
        ("Not-Halt ohne Befehlszeile", "K6.3"),
    ],
    "v11_einrichten": [
        ("Szene im Szenen-Editor anlegen", "Zeit zaehlt fuer K1.3"),
        ("Posen einlernen", "K1.3"),
        ("Ablauf zusammenstellen und speichern", "K1.3"),
        ("Ablauf in der Simulation geprueft", "K1.3"),
    ],
    "v3": [],
}


def git_root():
    try:
        return subprocess.check_output(["git", "rev-parse", "--show-toplevel"], cwd=ec.PKG_ROOT,
                                       text=True, stderr=subprocess.DEVNULL).strip()
    except Exception:
        return None


def code_diff(run, basis):
    """Geaenderte Zeilen Programmcode gegen basis (Arbeitskopie inkl. neuer Dateien),
    ohne Daten/Logs/Doku. Speichert Patch und numstat roh."""
    root = git_root()
    if not root:
        return {"fehler": "kein git-Repository gefunden"}
    excl = [":(exclude)*/data/*", ":(exclude)*/diag_logs/*", ":(exclude)*.md", ":(exclude)*.json",
            ":(exclude)*.yaml", ":(exclude)*.yml"]
    patch = subprocess.run(["git", "diff", basis, "--", "."] + excl, cwd=root, text=True,
                           capture_output=True).stdout
    num = subprocess.run(["git", "diff", "--numstat", basis, "--", "."] + excl, cwd=root, text=True,
                         capture_output=True).stdout
    alle = subprocess.run(["git", "diff", "--numstat", basis, "--", "."], cwd=root, text=True,
                          capture_output=True).stdout
    with open(run.path("git_diff.patch"), "w", encoding="utf-8") as f:
        f.write(patch)
    run.files.append("git_diff.patch")
    rows, plus, minus = [], 0, 0
    for line in num.splitlines():
        a, d, p = line.split("\t", 2)
        a, d = (0 if a == "-" else int(a)), (0 if d == "-" else int(d))
        plus, minus = plus + a, minus + d
        rows.append([p, a, d])
    # neue, ungetrackte Code-Dateien (git diff sieht sie nicht): Zeilen zaehlen
    neu = subprocess.run(["git", "ls-files", "--others", "--exclude-standard", "--", "."] + excl,
                         cwd=root, text=True, capture_output=True).stdout.split()
    for p in neu:
        try:
            with open(os.path.join(root, p), encoding="utf-8", errors="replace") as fh:
                n = sum(1 for _ in fh)
        except OSError:
            continue
        plus += n
        rows.append([p + " (neu, ungetrackt)", n, 0])
    run.write_csv("git_numstat.csv", ["datei", "hinzu", "entfernt"], rows,
                  f"geaenderte Code-Dateien gegen {basis} (ohne data/, diag_logs/, md/json/yaml)")
    nicht_code = [ln.split("\t", 2)[2] for ln in alle.splitlines()
                  if ln.split("\t", 2)[2] not in {r[0] for r in rows}]
    return {"basis": basis, "code_zeilen_hinzu": plus, "code_zeilen_entfernt": minus,
            "code_dateien": len(rows), "geaenderte_daten_und_konfig": nicht_code}


def main(argv=None):
    ap = argparse.ArgumentParser(description="Protokoll-Logger (V2, V9, V11, V3, frei).")
    ap.add_argument("protokoll", choices=["v2", "v9", "v11", "v3", "frei"])
    ap.add_argument("--betriebsart", choices=["sim", "real", "-"], default="-")
    ap.add_argument("--durchlauf", default="1", help="Nummer des Durchlaufs (nur Beschriftung)")
    ap.add_argument("--durchlaeufe", type=int, default=0,
                    help="v11/v3: so viele Ausfuehrungen/Takes abfragen (v11 Default: sim 10, real 3)")
    ap.add_argument("--person", default="", help="wer bedient (z. B. Nils, Person ohne Vorerfahrung)")
    ap.add_argument("--system", default="", help="Rechner/Netz (z. B. 'frischer Laptop, Uni-WLAN')")
    ap.add_argument("--aufgabe", default="", help="v11: welche Aufgabe (Gegenstand, Weg, Hand)")
    ap.add_argument("--git-basis", default="", help="v11: Commit vor dem Einrichten (z. B. b58d319)")
    ap.add_argument("--schritte", default="", help="frei: 'Schritt A;Schritt B;...'")
    ap.add_argument("--liste", action="store_true", help="Schritte nur anzeigen")
    ec.add_common_args(ap, "<protokoll>")
    a = ap.parse_args(argv)

    if a.protokoll == "v2":
        schritte = PROTOKOLLE["v2"]
    elif a.protokoll == "v9":
        schritte = PROTOKOLLE["v9"]
    elif a.protokoll == "v11":
        n = a.durchlaeufe or (3 if a.betriebsart == "real" else 10)
        schritte = PROTOKOLLE["v11_einrichten"] + [
            (f"Ausfuehrung {k + 1}/{n}", "Ablauf vollstaendig und ohne Eingriff?") for k in range(n)]
    elif a.protokoll == "v3":
        n = a.durchlaeufe or 5
        schritte = [(f"Take {k + 1}", "Box von A nach B, Erfolg? Notiz: Dateiname der Aufnahme") for k in range(n)]
    else:
        schritte = [(s.strip(), "") for s in a.schritte.split(";") if s.strip()]
    if a.liste:
        for i, (s, h) in enumerate(schritte, 1):
            print(f"{i:2d}. {s}  -- {h}")
        return 0

    versuch = {"v2": "v2_funktion", "v9": "v9_bedienaufwand", "v11": "v11_aufgabe",
               "v3": "v3_video", "frei": "protokoll"}[a.protokoll]
    mode = {"sim": "Simulation", "real": "Realbetrieb", "-": "Protokoll"}[a.betriebsart]
    run = ec.Run("protokoll.py", versuch, mode,
                 {"protokoll": a.protokoll, "durchlauf": a.durchlauf, "person": a.person,
                  "system": a.system, "aufgabe": a.aufgabe, "git_basis": a.git_basis,
                  "schritte": [s for s, _ in schritte]}, out_root=a.out)
    cols = ["nr", "schritt", "kriterium", "ergebnis", "zahl", "notiz", "start", "ende", "dauer_s"]
    f = open(run.path("schritte.csv"), "w", newline="", encoding="utf-8")
    for line in run.header_lines("ein Schritt je Zeile, sofort geschrieben"):
        f.write(line + "\n")
    w = csv.writer(f)
    w.writerow(cols)
    f.flush()
    run.files.append("schritte.csv")
    print(f"[protokoll] {a.protokoll} ({mode}), Durchlauf {a.durchlauf}. Ausgabe: {run.dir}")
    print("  Enter = ok | n = nicht ok | s = uebersprungen | z <Zahl> | Text = Notiz | q = Ende\n")

    ergebnisse, t_proto = [], time.monotonic()
    abgebrochen = False
    try:
        for i, (schritt, krit) in enumerate(schritte, 1):
            print(f"{i:2d}/{len(schritte)}  {schritt}" + (f"   [{krit}]" if krit else ""))
            start, t0 = dt.datetime.now(), time.monotonic()
            ergebnis, zahl, notiz = "ok", "", ""
            while True:
                s = input("   > ").strip()
                if s == "q":
                    raise KeyboardInterrupt
                if s.startswith("z "):
                    zahl = s[2:].strip().replace(",", ".")
                    print(f"     Zahl {zahl} erfasst. Enter zum Abschliessen, oder Notiz.")
                    continue
                if s == "n":
                    ergebnis = "nicht ok"
                    notiz = input("   Notiz (was ist passiert?) > ").strip()
                elif s == "s":
                    ergebnis = "uebersprungen"
                    notiz = input("   Grund > ").strip()
                elif s:
                    notiz = s
                break
            ende = dt.datetime.now()
            row = [i, schritt, krit, ergebnis, zahl, notiz, start.isoformat(timespec="seconds"),
                   ende.isoformat(timespec="seconds"), round(time.monotonic() - t0, 1)]
            w.writerow([ec._fmt(x) for x in row])
            f.flush()
            os.fsync(f.fileno())
            ergebnisse.append(dict(zip(cols, row)))
    except (KeyboardInterrupt, EOFError):
        abgebrochen = True
        print("\n[protokoll] beendet, bisherige Schritte sind gespeichert.")
    f.close()

    summary = {"protokoll": a.protokoll, "durchlauf": a.durchlauf, "abgebrochen": abgebrochen,
               "schritte_gesamt": len(schritte), "schritte_erfasst": len(ergebnisse),
               "ok": sum(r["ergebnis"] == "ok" for r in ergebnisse),
               "nicht_ok": [r["schritt"] for r in ergebnisse if r["ergebnis"] == "nicht ok"],
               "uebersprungen": [r["schritt"] for r in ergebnisse if r["ergebnis"] == "uebersprungen"],
               "dauer_gesamt_s": round(time.monotonic() - t_proto, 1),
               "zahlen": {r["schritt"]: r["zahl"] for r in ergebnisse if r["zahl"] != ""}}
    if a.protokoll == "v9":
        k61 = [r for r in ergebnisse if r["nr"] <= 8]
        summary["k6_1_dauer_min"] = round(sum(r["dauer_s"] for r in k61) / 60.0, 1)
        summary["k6_1_schritte"] = sum(r["ergebnis"] != "uebersprungen" for r in k61)
    if a.protokoll == "v11":
        einr = [r for r in ergebnisse if r["nr"] <= len(PROTOKOLLE["v11_einrichten"])]
        aus = [r for r in ergebnisse if r["nr"] > len(PROTOKOLLE["v11_einrichten"])]
        summary["k1_3_einrichten_min"] = round(sum(r["dauer_s"] for r in einr) / 60.0, 1)
        summary["ausfuehrungen_erfolg"] = f"{sum(r['ergebnis'] == 'ok' for r in aus)}/{len(aus)}"
        if a.git_basis:
            summary["k1_2"] = code_diff(run, a.git_basis)
            print(f"[protokoll] K1.2: {summary['k1_2']}")
    run.finish(summary)
    return 0


if __name__ == "__main__":
    sys.exit(main())
