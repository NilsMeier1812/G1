# V2, V3, V9, V11 Protokolle — Anleitung

## Zweck

Für Versuche ohne eigenes Messsignal führt `protokoll.py` durch die
Schritte, nimmt je Schritt Ergebnis, Uhrzeit, Dauer und Notiz auf und
schreibt **jeden Schritt sofort** in `schritte.csv`. Das Werkzeug sendet
nichts an den Roboter.

Eingabe je Schritt: **Enter** = ok, **n** = nicht ok (danach Notiz),
**s** = übersprungen (danach Grund), **z 4** = Zahl erfassen (z. B.
Bedienhandlungen), beliebiger **Text** = Notiz, **q** = beenden.

## V2 Funktionsprüfung

```bash
python3 tools/eval/protokoll.py v2 --betriebsart sim  --durchlauf 1
python3 tools/eval/protokoll.py v2 --betriebsart real --durchlauf 1
```

Acht Funktionen: Verbinden, Arme übernehmen, Pose anfahren, Greifen,
Gehen, Arme zurückgeben, Not-Halt, Voll-Notaus (real nur am Kran).
Je Betriebsart dreimal.

## V9 Bedienaufwand

```bash
python3 tools/eval/protokoll.py v9 --durchlauf 1 --person "…" --system "…"
```

Schritte 1–6 aus [01-A-Installation.md](01-A-Installation.md) bis zur
ersten Bewegung (K6.1: Summe der Zeiten und Zahl der Schritte), dann die
Bedienhandlungen bis zur ersten Arm- und Gehbewegung (`z <Zahl>`, K6.2) und
je Grundfähigkeit, ob sie ohne Befehlszeile ging (K6.3). Das Protokoll
startet am besten auf einem zweiten Gerät oder in einem Terminal, das die
Installation nicht stört.

## V11 Neue Aufgabe

```bash
git -C .. rev-parse --short HEAD          # Commit vor dem Einrichten merken
python3 tools/eval/protokoll.py v11 --betriebsart sim  --aufgabe "…" --git-basis <commit>
python3 tools/eval/protokoll.py v11 --betriebsart real --aufgabe "…" --git-basis <commit>
```

Erst vier Einrichtungsschritte (Szene, Posen, Ablauf, Prüfung in der Sim;
Zeit = K1.3), dann je Ausführung Erfolg ja/nein (Sim 10, real 3). Mit
`--git-basis` zählt das Werkzeug am Ende die geänderten Zeilen
Programmcode gegen diesen Commit (K1.2, ohne `data/`, Doku, JSON/YAML) und
speichert `git_diff.patch` und `git_numstat.csv`.

## V3 Video

```bash
python3 tools/eval/protokoll.py v3 --durchlaeufe 5
```

Je Take Erfolg und als Notiz den Dateinamen der Aufnahme.

## Ausgabe

`data/eval/<v2_funktion|v9_bedienaufwand|v11_aufgabe|v3_video>/<datum-uhrzeit>/`
mit `schritte.csv` (Rohdaten), `summary.json` und bei V11 dem Diff.
