# Notaus — Anleitung

Richtet sich an alle, die den G1 bedienen. Alle Wege, den Roboter
anzuhalten, an einer Stelle. Technik: [51-T-Notaus.md](51-T-Notaus.md).
Sicherheitsablauf am echten Roboter: [50-A-Echter-Roboter.md](50-A-Echter-Roboter.md).

## Stufen

| Stufe | Auslösen | Was passiert (echter G1) |
|---|---|---|
| **Stopp** | Controller **Kreuz** (Xbox **A**), Stick loslassen | Hand steht sofort, geplante Bewegung bricht ab. Roboter bleibt, wie er ist |
| **Gehen stoppen** | **L2 loslassen** (Totmann), GUI-Gehknopf loslassen | G1 bleibt stehen, balanciert weiter |
| **NOT-HALT** | Demo-GUI **NOT-HALT**, Controller **PS** (Xbox-Taste), Handy **NOT-HALT** | Arme schlaff (sacken gedämpft ab), Hände aus (halten ihre Stellung), Hüftdrehung steht, **Taille gehalten**, Beine `StopMove`: der G1 **bleibt stehen** |
| **Voll-Notaus** | Demo-GUI **VOLL-NOTAUS 1,5 s halten**, Controller **R1 + L1 + PS 1,5 s halten** (Xbox **RB + LB + Xbox-Taste**) | ganzer G1 in **Damp**, auch Beine und Taille: er **sackt zusammen** (Kran!) |
| **Unitree-Fernbedienung** | Damp an der Fernbedienung | wirkt an der Firmware, unabhängig von PC und Stack |

Beim Voll-Notaus vibriert der Controller während der 1,5 s; vorzeitig
loslassen bricht ab, der NOT-HALT vom PS-Druck bleibt aber bestehen.
Bricht die Funkverbindung (Bluetooth) mitten im Halten kurz ab, **einfach
weiter halten**: kommt der Controller innerhalb von 4 s mit weiter
gedrückten Tasten zurück, zählt das Halten weiter und der Voll-Notaus kommt
0,3 s danach (die Vibration hört während des Abrisses auf). Erst nach mehr
als 4 s ohne Verbindung fängt das Halten von vorn an.

In der Demo-GUI sitzt **VOLL-NOTAUS** direkt unter dem NOT-HALT. Gleiches
Prinzip: schon das Drücken löst den normalen NOT-HALT aus, der Knopf füllt
sich von links rot, nach 1,5 s ununterbrochenem Halten folgt der
Voll-Notaus. Vorher loslassen bricht nur die Eskalation ab. Ein Voll-Notaus
vom Controller wird in der GUI genauso angezeigt.

## In der Simulation

Seit 2026-12-03 wie am echten G1 getrennt:

- **NOT-HALT:** Arme schlaff, die Beine bleiben stehen. Steht der Roboter, hält
  der Stand-Regler ihn; geht er, bremst die Lauf-Policy aus und übergibt an den
  Stand-Regler. Gehen und Moduswechsel sind gesperrt, bis quittiert ist.
  Quittieren lässt ihn stehen (wie real).
- **Voll-Notaus:** ganzer Roboter weich (DAMP), er fällt um. »Roboter
  zurücksetzen« stellt ihn wieder auf
  ([40-A-Simulation.md](40-A-Simulation.md#nur-in-der-sim)).
- **Sicherheitsnetz:** Kommt der Roboter nach dem NOT-HALT nicht zum Stehen
  (alte Lauf-Policy `g1_wholebody` mit schlaffen Armen ab etwa 0,7 m/s), geht
  er nach insgesamt 4 s Policy in DAMP, statt weiterzulaufen.

Altes Verhalten (NOT-HALT = DAMP) wie real mit `G1_ESTOP_DAMP_LEGS=1`.

## Quittieren

Nach einem NOT-HALT ist alles gesperrt, bis quittiert wird:

| | Sim | Echter G1 |
|---|---|---|
| Demo-GUI | einen Modus wählen (GREIFEN/GEHEN) | Startleiste **NOT-HALT quittieren** bzw. **VOLL-NOTAUS quittieren** (»Start«) |
| Handy | **Start** (mit Recht »Bedienen«) | **Start** |
| Controller | geht nicht, absichtlich | geht nicht, absichtlich |

**Echter G1:** Beim Quittieren werden die schlaffen Arme an ihrer
gemessenen Stellung übernommen (kein Sprung), fahren geplant in die
Grundhaltung des Onboard-Reglers und gehen dann weich (Gewicht 1→0, 2 s) an
ihn zurück. Danach stehen sie bei Preparation und Walk wie nach dem
Einschalten. Vorher blieben sie bis GREIFEN schlaff: der Onboard-Regler konnte
sie bei Preparation/Walk nicht posieren (Arme baumelten, standen verdreht
hinter dem Körper, sprangen). GREIFEN oder **R2** während der Rückfahrt hält
die Arme sofort dort. Ist die Hüfte gedreht, bleiben die Arme schlaff (kein
automatisches Zurückdrehen); dann GREIFEN und Hüfte zur Mitte.
`G1_ESTOP_ACK_RETURN_ARMS=0` schaltet zurück auf das alte Verhalten.

**Sim:** die Arme bleiben schlaff, bis ein Modus gewählt wird (GREIFEN,
Controller **R2**). Stand der G1 vorher im Walk-Modus oder in Preparation,
bleibt er darin (kein Sprung nach FSM 4, Damp ist nicht nötig).

Der Controller vergisst beim NOT-HALT seinen Modus (wie die Demo-GUI):
nach dem Quittieren ist das erste **L2** (GEHEN) bzw. **R2** (GREIFEN) wieder
ein voller Moduswechsel, die GUI folgt. Liegen die schlaffen Hände an der
Hüfte, lassen sie sich nach dem Übernehmen wieder bewegen, nur nicht weiter
in den Körper hinein ([20-T-Arm-Manipulation.md](20-T-Arm-Manipulation.md#laufzeit-gate-_apply_collision_gate)).

Nach dem **Voll-Notaus** quittiert »Start« nur; der G1 bleibt in Damp.
Aufstehen: Startleiste **Preparation**, dann **Walk**.

## Was zusätzlich von selbst anhält

- **Controller-Abriss:** 0,3 s kein Signal → Gehen stoppt; `loco_client`
  stoppt nach 0,5 s ohne Gehbefehl, jedes Gehkommando gilt am G1 nur 1 s.
- **Controller sperren** (Options / Xbox Menu): zum Ablegen. Gesperrt wirken
  nur noch PS (NOT-HALT), der Voll-Notaus und Options (entsperren),
  [11-A-Controller.md](11-A-Controller.md#controller-sperren-options).
- **Handy:** »Daten alt« nach 1,5 s ohne Status sperrt alles außer NOT-HALT.
  Der Handy-NOT-HALT läuft über den PC; hängt der PC, wirkt er nicht
  ([12-A-Handy.md](12-A-Handy.md)).
- **Real beenden** (Demo-GUI) gibt die Arme ab, bevor der Stack stoppt; ein
  NOT-HALT bricht das ab.

## Was im Ernstfall

| Situation | Reaktion |
|---|---|
| Arm fährt falsch, aber ruhig | Kreuz bzw. GREIFEN verlassen |
| Ruck, Schwingen, Kontakt mit Mensch oder Objekt | **NOT-HALT** (GUI, PS, Handy) |
| G1 soll sofort ganz weich werden | **Voll-Notaus**: GUI-Knopf oder R1 + L1 + PS 1,5 s halten |
| Sturz droht, PC reagiert nicht | **Unitree-Fernbedienung** |

Die Tabelle »Notaus-Reflex« in
[50-A-Echter-Roboter.md](50-A-Echter-Roboter.md#notaus-reflex-auswendig-lernen)
ist dieselbe Liste in Bedienbegriffen; vor dem ersten Lauf am echten G1
auswendig lernen.

## Altes Verhalten zurückholen

| Variable | Wirkung |
|---|---|
| `G1_ESTOP_DAMP_LEGS=1` | NOT-HALT schickt zusätzlich `Damp` an die Beine (vor 2026-10-15 Standard); Sim: NOT-HALT wieder DAMP wie vor 2026-12-03 |
| `G1_ESTOP_WAIST_HOLD=false` | Taille beim NOT-HALT schlaff statt gehalten |
| `G1_ESTOP_ACK_RETURN_ARMS=0` | Arme nach dem Quittieren schlaff bis GREIFEN (alt) statt Rückgabe an den Onboard-Regler |
| `G1_PS4_PS_ESTOP=0` | PS am Controller nur Stopp wie Kreuz, kein NOT-HALT |
| `G1_XBOX_PS_BUTTON=view` | NOT-HALT am Xbox-Controller auf View statt Xbox-Taste |
| `G1_PHONE_VIEW_ESTOP=0` | Handys im Modus »Ansicht« dürfen keinen NOT-HALT |
