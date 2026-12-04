#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Demo-GUI »Hand bewegen« -> Auswahl »Box«: einrasten auf den kommandierten
Haenden, beide Haende starr bewegen, Grenze/Ablehnung vom arm_controller,
loesen beim Verlassen. Offscreen, ohne Roboter (Publisher abgefangen)."""
import json
import os
import time

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("PyQt6")
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import rclpy                                       # noqa: E402
from PyQt6.QtWidgets import QApplication          # noqa: E402

ID = (0.0, 0.0, 0.0, 1.0)
CMD = {"left": ([0.30, 0.18, 0.10], ID), "right": ([0.30, -0.18, 0.10], ID)}


@pytest.fixture
def gui(monkeypatch):
    monkeypatch.setenv("G1_SIM_MODE", "true")
    rclpy.init()
    app = QApplication.instance() or QApplication([])
    assert app is not None
    from g1pilot.teleoperation import demo_gui as dg
    node = dg.DemoNode()
    g = dg.DemoGUI(node)
    g.jog_timer.stop()
    sent, locks = [], []
    cmd = dict(CMD)
    node.box_cmd = lambda: (cmd.get("left"), cmd.get("right"))
    node.publish_hand_goal = lambda side, p, q: sent.append((side, list(p), tuple(q)))
    node.send_box_lock = lambda active: locks.append(active)
    try:
        yield g, sent, locks, cmd
    finally:
        g.close()
        node.tf_listener.executor.shutdown()
        node.tf_listener.dedicated_listener_thread.join(timeout=2.0)
        node.tf_node.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


def test_box_button_exists_and_locks(gui):
    g, sent, locks, _ = gui
    jog = g.manip_panel.jog
    assert "Box" in jog.side_btns
    jog.set_side("Box")
    g._box_sync()
    assert g._box.engaged and locks == [True]
    g._box_sync()                                   # idempotent
    assert locks == [True]
    jog.set_side("Beide")
    g._box_sync()
    assert not g._box.engaged and locks == [True, False]


def test_box_jog_moves_both_rigidly_and_holds(gui):
    g, sent, locks, _ = gui
    g.manip_panel.jog.set_side("Box")
    g._box_sync()
    now = time.monotonic()
    for k in range(5):
        g._box_jog(now + 0.03 * k, 0.03, (0.0, 0.0, 0.0), (0.0, 0.0, -1.0), True)
    left = [s for s in sent if s[0] == "left"][-1]
    right = [s for s in sent if s[0] == "right"][-1]
    assert left[1][0] > CMD["left"][0][0] and right[1][0] < CMD["right"][0][0]   # gieren rechts
    n = len(sent)
    g._box_jog(now + 0.2, 0.03, (0.0,) * 3, (0.0,) * 3, False)   # loslassen -> halten
    assert len(sent) == n + 2 and not g._box.moving


def test_box_limit_and_rejected(gui):
    g, sent, locks, _ = gui
    jog = g.manip_panel.jog
    jog.set_side("Box")
    g._box_sync()
    g._box_jog(time.monotonic(), 0.03, (0.1, 0.0, 0.0), (0.0,) * 3, True)
    g._on_box_status({"state": "limit", "side": "right", "reason": "Grenze"})
    assert g._box.blocked
    n = len(sent)
    g._box_jog(time.monotonic(), 0.03, (0.1, 0.0, 0.0), (0.0,) * 3, True)
    assert len(sent) == n                            # gesperrt bis losgelassen
    g._on_box_status({"state": "rejected", "reason": "Arme nicht uebernommen"})
    assert jog.side == "Beide" and not g._box.engaged


def test_box_without_command_poses_falls_back(gui):
    g, sent, locks, cmd = gui
    cmd.pop("left")
    jog = g.manip_panel.jog
    jog.set_side("Box")
    g._box_sync()
    assert jog.side == "Beide" and locks == []


def test_box_relocks_after_controller_unlock_in_grasp(gui):
    """arm_controller loest (NOT-HALT/GEHEN) -> GUI fordert in GREIFEN nach;
    neues »locked« setzt die Versaetze vom jetzigen Soll."""
    g, sent, locks, cmd = gui
    from g1pilot.teleoperation import demo_gui as dg
    g.mode = dg.MANIP
    g.manip_panel.jog.set_side("Box")
    g._box_sync()
    g._on_box_status({"state": "locked", "reason": "von demo_gui"})
    g._box_hb_t = 0.0
    g._box_sync()
    assert locks == [True]                          # bestaetigt: nichts nachfordern
    g._on_box_status({"state": "unlocked", "reason": "GEHEN"})
    g._box_sync()
    assert locks == [True, True]
    cmd["right"] = ([0.30, -0.16, 0.12], ID)        # Lage hat sich geaendert
    g._on_box_status({"state": "locked", "reason": "von demo_gui"})
    _, d, a, _, _ = g._box.estimate(cmd["left"], cmd["right"])
    assert d < 1e-9 and a < 1e-9
