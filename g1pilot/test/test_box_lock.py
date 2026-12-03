#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""BOX-Modus (teleoperation/box_lock.py) und seine Belegung am Controller.

ROS-frei: Box-Rahmen, starre Versaetze, Jog (Verschieben in Becken-Achsen,
Drehen um die Box-Achsen mit Drehpunkt Box-Mitte), Vorlauf, Halten, Grenze
(an der zurueckliegenden Hand), Sperre bis zum Loslassen. Dazu
ArmTeleopLogic: Steuerkreuz ↑ in BEIDE = BOX, ↑ = loesen, Kreis gesperrt,
eine Sollbewegung fuer die Box, LED pink, Statuszeile.
"""
import math

import pytest

from g1pilot.teleoperation import box_lock as bl
from g1pilot.teleoperation import ps4_layout as L
from g1pilot.teleoperation import status_line as sl
from g1pilot.teleoperation.hand_jog import qangle, qfrom_rotvec, qmul
from g1pilot.teleoperation.ps4_arm_teleop import COLORS, ArmTeleopLogic

ID = (0.0, 0.0, 0.0, 1.0)
# Wie »Box fixieren«: Haende 32 cm auseinander, 25 cm vor dem Becken.
LEFT = ([0.25, 0.16, 0.07], qfrom_rotvec(0.0, 0.0, -0.4))
RIGHT = ([0.25, -0.16, 0.07], qfrom_rotvec(0.0, 0.0, 0.4))


def dist(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


def rel(l_pose, r_pose):
    """Lage der rechten Hand im Rahmen der linken -> (pos, quat)."""
    return bl.pmul(bl.pinv(l_pose), r_pose)


def assert_rigid(goals, ref=(LEFT, RIGHT), tol=1e-9):
    r0 = rel(*ref)
    r1 = rel(goals["left"], goals["right"])
    assert dist(r0[0], r1[0]) < tol
    assert qangle(r0[1], r1[1]) < 1e-6


# ── Mathematik ──────────────────────────────────────────────────────────
def test_pose_ops_roundtrip():
    a = ([0.1, -0.2, 0.3], qfrom_rotvec(0.2, -0.4, 0.9))
    b = ([-0.3, 0.05, 0.2], qfrom_rotvec(-1.0, 0.3, 0.1))
    ab = bl.pmul(a, b)
    back = bl.pmul(bl.pinv(a), ab)
    assert dist(back[0], b[0]) < 1e-12 and qangle(back[1], b[1]) < 1e-7
    v = bl.qrot(qfrom_rotvec(0.0, 0.0, math.pi / 2), [1.0, 0.0, 0.0])
    assert dist(v, [0.0, 1.0, 0.0]) < 1e-12


def test_box_frame_middle_y_to_left_x_forward():
    c, q = bl.box_frame(LEFT, RIGHT)
    assert dist(c, [0.25, 0.0, 0.07]) < 1e-12
    assert dist(bl.qrot(q, [0, 1, 0]), [0, 1, 0]) < 1e-9     # y: rechts -> links
    assert dist(bl.qrot(q, [1, 0, 0]), [1, 0, 0]) < 1e-9     # x: vor
    # Haende uebereinander / hintereinander: Rahmen bleibt rechtshaendig, y zur linken Hand
    for l_, r_ in (([0.3, 0.0, 0.3], [0.3, 0.0, 0.0]), ([0.4, 0.0, 0.1], [0.2, 0.0, 0.1])):
        c, q = bl.box_frame((l_, ID), (r_, ID))
        y = bl.qrot(q, [0, 1, 0])
        d = [l_[i] - r_[i] for i in range(3)]
        n = math.sqrt(sum(x * x for x in d))
        assert dist(y, [x / n for x in d]) < 1e-9
    assert bl.box_frame(([0.3, 0.01, 0.1], ID), ([0.3, -0.01, 0.1], ID)) is None


# ── BoxJog ──────────────────────────────────────────────────────────────
def test_engage_needs_both_commanded_hands():
    b = bl.BoxJog()
    assert "fehlt" in b.engage(None, RIGHT)
    assert "nah" in b.engage(([0.3, 0.01, 0.1], ID), ([0.3, -0.01, 0.1], ID))
    assert not b.engaged
    assert b.engage(LEFT, RIGHT) is None and b.engaged and not b.moving
    # Versaetze geben die Haende exakt wieder
    g = b.goals(bl.box_frame(LEFT, RIGHT))
    for s, p in (("left", LEFT), ("right", RIGHT)):
        assert dist(g[s][0], p[0]) < 1e-12 and qangle(g[s][1], p[1]) < 1e-7


def test_translate_moves_both_hands_equally():
    b = bl.BoxJog()
    b.engage(LEFT, RIGHT)
    g = b.step(LEFT, RIGHT, (0.0, 0.0, 0.1), (0.0,) * 3, 0.1, 0.5, 1.0)
    assert_rigid(g)
    for s, p in (("left", LEFT), ("right", RIGHT)):
        assert dist(g[s][0], [p[0][0], p[0][1], p[0][2] + 0.01]) < 1e-12
        assert qangle(g[s][1], p[1]) < 1e-7


def test_yaw_right_left_hand_forward_right_hand_back():
    """Nils' Beispiel: Box nach rechts drehen -> linke Hand vor, rechte zurueck,
    beide drehen mit; Drehpunkt = Box-Mitte (bleibt stehen)."""
    b = bl.BoxJog()
    b.engage(LEFT, RIGHT)
    ang = math.radians(10.0)
    g = b.step(LEFT, RIGHT, (0.0,) * 3, (0.0, 0.0, -ang), 1.0, 1.0, 1.0)
    assert_rigid(g)
    assert g["left"][0][0] > LEFT[0][0] + 0.02            # links vor
    assert g["right"][0][0] < RIGHT[0][0] - 0.02          # rechts zurueck
    mid = [(g["left"][0][i] + g["right"][0][i]) / 2 for i in range(3)]
    assert dist(mid, [0.25, 0.0, 0.07]) < 1e-9            # Drehpunkt Mitte
    for s, p in (("left", LEFT), ("right", RIGHT)):
        assert abs(qangle(g[s][1], p[1]) - ang) < 1e-6    # beide drehen mit
    assert abs(qangle(b.target[1], bl.box_frame(LEFT, RIGHT)[1]) - ang) < 1e-6


def test_rotation_about_box_axes_after_yaw():
    """Gedreht wird um die BOX-Achsen: nach 90 Grad Gieren ist Rollen (um
    Box-x) ein Kippen um die Becken-y-Achse -- die Hand-Hand-Achse bleibt die
    Drehachse fuer Nicken."""
    b = bl.BoxJog()
    b.engage(LEFT, RIGHT)
    b.step(LEFT, RIGHT, (0.0,) * 3, (0.0, 0.0, math.radians(30)), 1.0, 1.0, 1.0)
    l_, r_ = b.goals(b.target)["left"], b.goals(b.target)["right"]
    axis = [l_[0][i] - r_[0][i] for i in range(3)]
    # Nicken: Handpunkte liegen AUF der Achse -> sie bleiben stehen
    g = b.step(l_, r_, (0.0,) * 3, (0.0, math.radians(20), 0.0), 1.0, 1.0, 1.0)
    assert dist(g["left"][0], l_[0]) < 1e-9 and dist(g["right"][0], r_[0]) < 1e-9
    assert abs(qangle(g["left"][1], l_[1]) - math.radians(20)) < 1e-6
    assert abs(axis[0]) > 0.1                              # Achse wirklich gedreht


def test_lead_limited_against_commanded_box():
    b = bl.BoxJog()
    b.engage(LEFT, RIGHT)
    for _ in range(50):           # Arm folgt nicht (Kommando bleibt stehen)
        g = b.step(LEFT, RIGHT, (0.2, 0.0, 0.0), (0.0, 0.0, 1.0), 0.05, 0.04, 0.2)
    assert b.target[0][0] - 0.25 <= 0.04 + 1e-9
    assert qangle(b.target[1], bl.box_frame(LEFT, RIGHT)[1]) <= 0.2 + 1e-9
    assert_rigid(g)


def test_hold_at_commanded_box_and_evens_out_distortion():
    b = bl.BoxJog()
    b.engage(LEFT, RIGHT)
    b.step(LEFT, RIGHT, (0.1, 0.0, 0.0), (0.0,) * 3, 0.1, 0.5, 1.0)
    # Kommandiert: links 4 mm weiter als rechts (Verzerrung)
    l_ = ([LEFT[0][0] + 0.010, LEFT[0][1], LEFT[0][2]], LEFT[1])
    r_ = ([RIGHT[0][0] + 0.006, RIGHT[0][1], RIGHT[0][2]], RIGHT[1])
    _, d, _, _, _ = b.estimate(l_, r_)
    assert abs(d - 0.004) < 1e-9 and not b.distorted(l_, r_)
    g = b.hold(l_, r_)
    assert not b.moving and set(g) == {"left", "right"}
    assert_rigid(g)
    assert abs(g["left"][0][0] - (LEFT[0][0] + 0.008)) < 1e-9     # Mitte
    assert b.hold(l_, r_) == {}                                   # nichts mehr zu halten


def test_limit_holds_at_lagging_hand_and_blocks_until_released():
    b = bl.BoxJog()
    b.engage(LEFT, RIGHT)
    b.step(LEFT, RIGHT, (0.2, 0.0, 0.0), (0.0,) * 3, 0.1, 0.5, 1.0)
    # rechte Hand kommt nicht weiter (Reichweite), linke ist 15 mm voraus
    l_ = ([LEFT[0][0] + 0.015, LEFT[0][1], LEFT[0][2]], LEFT[1])
    assert b.distorted(l_, RIGHT)
    g = b.limit(l_, RIGHT, side="right", reason="Reichweite")
    assert_rigid(g)
    assert abs(g["right"][0][0] - RIGHT[0][0]) < 1e-9     # an der zurueckliegenden Hand
    assert b.blocked and not b.moving and b.last_limit == ("right", "Reichweite")
    assert b.step(LEFT, RIGHT, (0.2, 0.0, 0.0), (0.0,) * 3, 0.1, 0.5, 1.0) == {}
    assert not b.unblock_if_idle(True)
    assert b.unblock_if_idle(False) and not b.blocked
    assert b.step(LEFT, RIGHT, (-0.1, 0.0, 0.0), (0.0,) * 3, 0.1, 0.5, 1.0)


def test_release_and_rebase():
    b = bl.BoxJog()
    b.engage(LEFT, RIGHT)
    b.step(LEFT, RIGHT, (0.1, 0.0, 0.0), (0.0,) * 3, 0.1, 0.5, 1.0)
    b.release()
    assert not b.engaged and not b.moving and b.step(LEFT, RIGHT, (0.1, 0, 0), (0,) * 3,
                                                     0.1, 0.5, 1.0) == {}
    # rebase: neue Lage (z. B. nach NOT-HALT + ENABLE abgesackt) = neue Box
    b.engage(LEFT, RIGHT)
    r_ = ([RIGHT[0][0], RIGHT[0][1] + 0.01, RIGHT[0][2] - 0.02], RIGHT[1])
    assert b.rebase(LEFT, r_) is None
    _, d, a, _, _ = b.estimate(LEFT, r_)
    assert d < 1e-12 and a < 1e-7


# ── Controller-Belegung ─────────────────────────────────────────────────
def _press(lg, btn, t, axes=None):
    b = [0] * L.NUM_BUTTONS
    b[btn] = 1
    out = lg.update(axes or [0.0] * L.NUM_AXES, b, t)
    out += lg.update(axes or [0.0] * L.NUM_AXES, [0] * L.NUM_BUTTONS, t + 0.02)
    return out


def test_dpad_up_twice_box_up_again_both():
    lg = ArmTeleopLogic()
    out = _press(lg, L.DPAD_UP, 0.0)
    assert lg.selection == "both" and ("box", True) not in out
    out = _press(lg, L.DPAD_UP, 0.1)
    assert lg.selection == "box" and ("box", True) in out and ("changed",) in out
    assert lg.sides == ("left", "right")
    assert lg.color() == COLORS["box"] and "BOX" in lg.label()
    out = _press(lg, L.DPAD_UP, 0.2)
    assert lg.selection == "both" and ("box", False) in out
    # aus BOX direkt nach links: erst loesen, dann rechte Hand halten
    _press(lg, L.DPAD_UP, 0.3)
    out = _press(lg, L.DPAD_LEFT, 0.4)
    assert lg.selection == "left"
    assert out.index(("box", False)) < out.index(("hold", ("right",)))


def test_box_circle_blocked_square_closes():
    lg = ArmTeleopLogic(selection="box")
    out = _press(lg, L.CIRCLE, 0.0)
    assert ("box_open_blocked",) in out and not [c for c in out if c[0] == "hand"]
    out = _press(lg, L.SQUARE, 0.1)
    assert ("hand", "left", "close") in out and ("hand", "right", "close") in out


def test_box_twist_is_one_box_motion():
    lg = ArmTeleopLogic(selection="box", axis_snap_deg=0.0)
    a = [0.0] * L.NUM_AXES
    a[L.LY] = 1.0
    tw = lg.twist(a)
    assert set(tw) == {"box"} and tw["box"][0][0] > 0.0
    lg.mode = "turn"
    a = [0.0] * L.NUM_AXES
    a[L.LX] = -1.0                      # Stick rechts = Box nach rechts gieren
    tw = lg.twist(a)
    assert tw["box"][1][2] < 0.0 and tw["box"][0] == (0.0, 0.0, 0.0)
    assert lg.twist([0.0] * L.NUM_AXES) == {}


def test_set_selection_from_gui_and_box_failed():
    lg = ArmTeleopLogic()
    out = lg.set_selection("box")
    assert lg.selection == "box" and ("box", True) in out
    assert lg.box_failed() and lg.selection == "both"
    assert not lg.box_failed()
    lg.set_selection("box")
    out = lg.set_selection("mirror")
    assert out[0] == ("box", False) and lg.selection == "mirror"


def test_status_line_box_label():
    st = ArmTeleopLogic(selection="box").status()
    st["connected"] = True
    text, color = sl.ps4_text(st, 0.1)
    assert "BOX" in text and color.lower() == "#ff28a0"
    keys = [k for k, _ in sl.ps4_help()]
    assert "Steuerkreuz hoch in BEIDE" in keys
