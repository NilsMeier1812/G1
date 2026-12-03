#!/usr/bin/env python3
"""
box_lock.py — BOX-Modus: beide Haende starr an einer gedachten Box (ohne Qt/ROS).

Gemeinsam genutzt vom Controller (ps4_arm_teleop.py) und der Demo-GUI
(demo_gui.py), so wie hand_jog.py fuer das normale »Hand bewegen«.

Idee (Nils 2026-12-03): Beim Einrasten werden die beiden Haende relativ
zueinander festgehalten. Bewegt/gedreht wird danach nur noch ein Box-Rahmen
zwischen den Haenden; der Drehpunkt liegt genau in der Mitte. Dreht man die
Box nach rechts, kommt die linke Hand nach vorn und die rechte geht zurueck,
beide drehen mit.

  Box-Rahmen B : Ursprung = Mitte der beiden Handpunkte; y = rechte -> linke
                 Hand, x = vor (Becken-x, senkrecht zu y gemacht), z = x × y.
  Versatz O_s  : B⁻¹ · Hand_s beim Einrasten (fest).
  Handziel     : B · O_s

WICHTIG: eingerastet wird auf den KOMMANDIERTEN Handposen
(/g1pilot/hand_cmd_pose, jog_reference "command"), nicht auf den gemessenen.
Die Klemmkraft einer gehaltenen Box steckt genau im Unterschied zwischen
kommandiert und gemessen (die Haende sollen "in" der Box stehen) -- auf der
Messung eingerastet waere diese Vorspannung weg und die Box rutschte.
Analyse: /mnt/project-files/analysen/box_lock_machbarkeit.md

Posen sind hier (pos[3], quat(x, y, z, w)) im JOG_FRAME (pelvis), wie in
hand_jog.py.
"""
import math

from g1pilot.teleoperation.hand_jog import (
    JOG_MAX_LEAD_FACTOR, qangle, qconj, qfrom_rotvec, qmul, qslerp,
)

# Topics zum arm_controller (der prueft gekoppelt, siehe arm_controller
# _box_*): Einrasten/Loesen (JSON {"active": bool, "source": str}) und
# Rueckmeldung (JSON, latched: state locked|unlocked|limit|rejected, ...).
BOX_LOCK_TOPIC = "/g1pilot/box_lock"
BOX_STATUS_TOPIC = "/g1pilot/box_lock/status"

# Verzerrung der KOMMANDIERTEN Box (Abstand/Winkel zwischen den Box-Schaetzungen
# aus linker und rechter Hand), ab der der Controller selbst anhaelt. Der
# arm_controller haelt schon bei box_pos_tol_m/box_ang_tol_deg (5 mm / 2 Grad)
# an -- das hier ist das Sicherheitsnetz, falls er das (alter Stand) nicht tut.
BOX_STOP_POS_M = 0.010
BOX_STOP_ANG_RAD = math.radians(4.0)
# Kleinster sinnvoller Handabstand fuers Einrasten.
BOX_MIN_HAND_DIST_M = 0.05


# ── Posen-Mathematik (pos, quat) ────────────────────────────────────────
def qrot(q, v):
    """Vektor v mit Quaternion q (x, y, z, w) drehen."""
    x, y, z, w = q
    # v' = v + 2w (u × v) + 2 u × (u × v), u = (x, y, z)
    ux, uy, uz = x, y, z
    cx = uy * v[2] - uz * v[1]
    cy = uz * v[0] - ux * v[2]
    cz = ux * v[1] - uy * v[0]
    ccx = uy * cz - uz * cy
    ccy = uz * cx - ux * cz
    ccz = ux * cy - uy * cx
    return [v[0] + 2.0 * (w * cx + ccx),
            v[1] + 2.0 * (w * cy + ccy),
            v[2] + 2.0 * (w * cz + ccz)]


def pmul(a, b):
    """Posen verketten: a · b."""
    pa, qa = a
    pb, qb = b
    r = qrot(qa, pb)
    return [pa[0] + r[0], pa[1] + r[1], pa[2] + r[2]], qnorm(qmul(qa, qb))


def pinv(a):
    pa, qa = a
    qi = qconj(qa)
    r = qrot(qi, pa)
    return [-r[0], -r[1], -r[2]], qi


def qnorm(q):
    n = math.sqrt(sum(c * c for c in q))
    if n < 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    q = tuple(c / n for c in q)
    return q if q[3] >= 0.0 else tuple(-c for c in q)


def qfrom_matrix(cols):
    """Rotationsmatrix aus Spalten (x, y, z) -> Quaternion (x, y, z, w)."""
    (m00, m10, m20), (m01, m11, m21), (m02, m12, m22) = cols
    tr = m00 + m11 + m22
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        q = ((m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25 * s)
    elif m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2.0
        q = (0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s)
    elif m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2.0
        q = ((m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s)
    else:
        s = math.sqrt(1.0 + m22 - m00 - m11) * 2.0
        q = ((m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s)
    return qnorm(q)


def pdist(a, b):
    """-> (Abstand m, Winkel rad) zweier Posen."""
    d = math.sqrt(sum((a[0][i] - b[0][i]) ** 2 for i in range(3)))
    return d, qangle(a[1], b[1])


def pmid(a, b):
    """Mitte zweier Posen (Position Mittelwert, Drehung halbe Slerp)."""
    return [(a[0][i] + b[0][i]) / 2.0 for i in range(3)], qslerp(a[1], b[1], 0.5)


def box_frame(left, right):
    """Box-Rahmen aus den beiden Handposen -> (pos, quat) oder None, wenn die
    Haende zu nah beieinander liegen."""
    pl, pr = left[0], right[0]
    y = [pl[i] - pr[i] for i in range(3)]
    n = math.sqrt(sum(c * c for c in y))
    if n < BOX_MIN_HAND_DIST_M:
        return None
    y = [c / n for c in y]
    # x = Becken-vor, senkrecht zu y; liegen die Haende vor/hinter einander
    # (y ~ x), statt dessen Becken-oben als Bezug.
    ref = [1.0, 0.0, 0.0] if abs(y[0]) < 0.9 else [0.0, 0.0, 1.0]
    d = sum(ref[i] * y[i] for i in range(3))
    x = [ref[i] - d * y[i] for i in range(3)]
    nx = math.sqrt(sum(c * c for c in x))
    x = [c / nx for c in x]
    z = [x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]]
    if ref[2] == 1.0:
        # Bezug oben: z soll nach oben zeigen -> Rahmen (x, y, z) neu ordnen
        x, z = z, x
        x = [-c for c in x]
    centre = [(pl[i] + pr[i]) / 2.0 for i in range(3)]
    return centre, qfrom_matrix((x, y, z))


# ── Box-Jog ─────────────────────────────────────────────────────────────
class BoxJog:
    """Zustand des BOX-Modus fuer EINEN Bediener (Controller oder GUI).

    engage(cmd_l, cmd_r)  -> None (eingerastet) oder Grund (Text)
    release()             -> Box loesen
    rebase(cmd_l, cmd_r)  -> Versaetze neu aus den aktuellen Haenden (nach
                             einem Neu-Einrasten im arm_controller)
    estimate(cmd_l, cmd_r)-> (Box, Verzerrung m, Verzerrung rad, Box_l, Box_r)
    step(...)             -> {side: (pos, quat)} Handziele oder {}
    hold(cmd_l, cmd_r)    -> {side: (pos, quat)} Halteziele (Fahrt vorbei)
    limit(cmd_l, cmd_r)   -> Halteziele an der Grenze; danach wirken die
                             Sticks erst wieder nach einmal Loslassen.

    Sollbewegung: lin (m/s) in Becken-Achsen (wie hand_jog), ang (rad/s) um die
    BOX-Achsen (x = vor, y = Hand-Hand-Achse nach links, z = oben), Drehpunkt
    Box-Mitte.
    """

    def __init__(self, stop_pos_m=BOX_STOP_POS_M, stop_ang_rad=BOX_STOP_ANG_RAD):
        self.stop_pos_m = float(stop_pos_m)
        self.stop_ang_rad = float(stop_ang_rad)
        self.off = None          # {side: (pos, quat)} Versatz Box -> Hand
        self.target = None       # (pos, quat) laufendes Box-Ziel (Fahrt) oder None
        self.last_twist = ((0.0,) * 3, (0.0,) * 3)
        self.blocked = False     # nach einer Grenze: erst Sticks loslassen
        self.last_limit = None   # (Seite, Grund) der letzten Grenze

    @property
    def engaged(self):
        return self.off is not None

    @property
    def moving(self):
        return self.target is not None

    def engage(self, cmd_l, cmd_r):
        if cmd_l is None or cmd_r is None:
            return "kommandierte Handpose fehlt (Arme nicht uebernommen?)"
        b = box_frame(cmd_l, cmd_r)
        if b is None:
            return "Haende zu nah beieinander"
        bi = pinv(b)
        self.off = {"left": pmul(bi, _pose(cmd_l)), "right": pmul(bi, _pose(cmd_r))}
        self.target = None
        self.blocked = False
        self.last_limit = None
        return None

    def rebase(self, cmd_l, cmd_r):
        """Versaetze aus den aktuellen Haenden neu bilden (die Box ist jetzt so,
        wie die Haende stehen) -- z. B. nachdem der arm_controller nach einem
        NOT-HALT neu eingerastet hat. -> engage-Ergebnis."""
        return self.engage(cmd_l, cmd_r)

    def release(self):
        self.off = None
        self.target = None
        self.blocked = False

    def goals(self, box):
        return {s: pmul(box, o) for s, o in self.off.items()}

    def estimate(self, cmd_l, cmd_r):
        """Box aus den kommandierten Haenden: je Hand eine Schaetzung, Mittel
        als Box, Abstand der beiden = Verzerrung."""
        bl = pmul(_pose(cmd_l), pinv(self.off["left"]))
        br = pmul(_pose(cmd_r), pinv(self.off["right"]))
        d, a = pdist(bl, br)
        return pmid(bl, br), d, a, bl, br

    def distorted(self, cmd_l, cmd_r):
        _, d, a, _, _ = self.estimate(cmd_l, cmd_r)
        return d > self.stop_pos_m or a > self.stop_ang_rad

    def step(self, cmd_l, cmd_r, lin, ang, dt, lead_m, lead_rad):
        """Einen Jog-Schritt der Box rechnen (Vorlauf gegen die Ist-Box wie
        hand_jog.jog_step). -> {side: Handziel} oder {} (gesperrt/unbekannt)."""
        if not self.engaged or cmd_l is None or cmd_r is None:
            return {}
        if self.blocked:
            return {}
        ref, _, _, _, _ = self.estimate(cmd_l, cmd_r)
        tgt = self.target if self.target is not None else ref
        rp, rq = ref
        # Verschieben (Becken-Achsen), Vorlauf entlang der Bewegung begrenzen
        p = [tgt[0][i] + lin[i] * dt for i in range(3)]
        d = [p[i] - rp[i] for i in range(3)]
        sp = math.sqrt(sum(c * c for c in lin))
        if sp > 1e-12:
            u = [c / sp for c in lin]
            along = sum(d[i] * u[i] for i in range(3))
            if along > lead_m:
                d = [d[i] - (along - lead_m) * u[i] for i in range(3)]
        n = math.sqrt(sum(c * c for c in d))
        n_max = JOG_MAX_LEAD_FACTOR * lead_m
        if n > n_max:
            d = [c * n_max / n for c in d]
        p = [rp[i] + d[i] for i in range(3)]
        # Drehen um die BOX-Achsen (von rechts multiplizieren), Drehpunkt
        # Box-Mitte = Ursprung von B (Position bleibt).
        dq = qfrom_rotvec(*(w * dt for w in ang))
        q = qnorm(qmul(tgt[1], dq))
        err = qangle(q, rq)
        if err > lead_rad:
            q = qslerp(rq, q, lead_rad / err)
        self.target = (p, q)
        self.last_twist = (tuple(lin), tuple(ang))
        return self.goals(self.target)

    def hold(self, cmd_l, cmd_r):
        """Fahrt beenden: Box auf die kommandierte Ist-Box -> beide Haende
        halten dort (eine kleine Verzerrung wird dabei ausgeglichen).
        -> {side: Halteziel} oder {} (keine Fahrt / unbekannt)."""
        was = self.target is not None
        self.target = None
        if not was or not self.engaged or cmd_l is None or cmd_r is None:
            return {}
        ref, _, _, _, _ = self.estimate(cmd_l, cmd_r)
        return self.goals(ref)

    def limit(self, cmd_l, cmd_r, side=None, reason=""):
        """Grenze erreicht (arm_controller meldet sie oder die Verzerrung ist
        zu gross): an der Box der zurueckliegenden Hand anhalten -- die andere
        faehrt die paar mm zurueck, die Box ist wieder starr. Danach erst nach
        einmal Loslassen der Sticks weiter. -> {side: Halteziel} oder {}."""
        self.blocked = True
        self.last_limit = (side, reason)
        tgt = self.target
        self.target = None
        if not self.engaged or cmd_l is None or cmd_r is None:
            return {}
        ref, _, _, bl, br = self.estimate(cmd_l, cmd_r)
        if tgt is None:
            return self.goals(ref)
        # zurueckliegend = weiter vom Ziel weg
        dl = sum(pdist(bl, tgt))
        dr = sum(pdist(br, tgt))
        return self.goals(bl if dl >= dr else br)

    def unblock_if_idle(self, twist_active):
        """Sticks losgelassen -> Grenze quittiert. -> True, wenn entsperrt."""
        if self.blocked and not twist_active:
            self.blocked = False
            return True
        return False


def _pose(p):
    return list(p[0]), tuple(p[1])
