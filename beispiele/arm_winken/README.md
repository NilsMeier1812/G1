# Beispielprojekt: Arm winken über die Arm-API

Zeigt, dass sich der G1-Stack erweitern lässt, **ohne eine Zeile im Kern
(`corvis/`) zu ändern**. Das Programm `winken.py` liegt bewusst außerhalb von
`corvis/`, nutzt nur die Python-Standardbibliothek und spricht ausschließlich
die dokumentierte Arm-Schnittstelle an (HTTP/JSON auf `localhost:8770`, siehe
`corvis/docs/21-A-Arm-API.md`).

## Aufruf

1. Stack starten (Simulation oder echter G1) und die Arme übernehmen
   (Demo-GUI **GREIFEN** bzw. Controller **R2**).
2. `python3 beispiele/arm_winken/winken.py`

Der rechte Arm hebt sich, winkt zweimal mit dem Ellbogen und fährt zurück in
die Ausgangsstellung. Jede Bewegung plant der `arm_controller` (Kollisions-
schutz, Grenzen, NOT-HALT gelten unverändert).

## Nachweis „Kern unverändert“

`nachweis_kern_unveraendert.sh` listet alle Commits, die dieses Beispiel
anlegen oder ändern, und zeigt per `git diff`, dass sie keine Datei außerhalb
von `beispiele/` berühren. Siehe `corvis/docs/75-A-Erweiterungsbeispiel.md`.
