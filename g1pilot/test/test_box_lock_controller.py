#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""BOX-Modus im arm_controller (ECHT-Modus gegen den Fake-G1).

Geprueft: Einrasten nur mit uebernommenen Armen, Nullraum-Zug im Box-Modus
klein, gekoppelte IK-Annahme (beide Haende gemeinsam verschoben bleibt starr,
eine Hand allein -> "limit" und beide Arme halten), geplante Fahrt nur eines
Arms wird abgelehnt, NOT-HALT und DISABLE loesen die Box.
Braucht rclpy + pinocchio (wie test_arm_controller_real).
"""
import json

import numpy as np
import pytest

from test_arm_controller_real import (  # noqa: F401  (Fixture)
    ac_module, _make_node, _close, _run, _reset_robot, _enable_and_raise, _bool,
)

pin = pytest.importorskip("pinocchio")


def _capture(node):
    seen = []
    pub = node.pub_box_status.publish
    node.pub_box_status.publish = lambda m: (seen.append(json.loads(m.data)), pub(m))
    return seen


def _cmd_status(node):
    seen = []
    pub = node.pub_cmd_status.publish
    node.pub_cmd_status.publish = lambda m: (seen.append(json.loads(m.data)), pub(m))
    return seen


def _lock(node, on=True):
    from std_msgs.msg import String
    node._on_box_lock(String(data=json.dumps({"active": on, "source": "test"})))


def _goal(node, side, T):
    from geometry_msgs.msg import PoseStamped
    ps = PoseStamped()
    ps.header.frame_id = "pelvis"
    ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, T.translation)
    q = pin.Quaternion(T.rotation)
    ps.pose.orientation.x, ps.pose.orientation.y = float(q.x), float(q.y)
    ps.pose.orientation.z, ps.pose.orientation.w = float(q.z), float(q.w)
    (node._left_goal_callback if side == "left" else node._right_goal_callback)(ps)


def _shift(T, dx=0.0, dy=0.0, dz=0.0):
    return pin.SE3(T.rotation, T.translation + np.array([dx, dy, dz]))


def test_lock_needs_enabled_arms(ac_module):
    _reset_robot()
    node = _make_node(ac_module)
    try:
        seen = _capture(node)
        _lock(node)
        assert not node._box_active
        assert seen[-1]["state"] == "rejected"
        nsg = node.ik_solver.null_space_gain
        _enable_and_raise(ac_module, node)
        _lock(node)
        assert node._box_active and seen[-1]["state"] == "locked"
        assert abs(node.ik_solver.null_space_gain - 0.03) < 1e-9
        assert seen[-1]["hand_dist_mm"] > 100.0
        _lock(node)                                    # doppelt (GUI + Controller)
        assert node._box_active and seen[-1]["state"] == "locked"
        _lock(node, False)
        assert not node._box_active and seen[-1]["state"] == "unlocked"
        assert abs(node.ik_solver.null_space_gain - nsg) < 1e-9
    finally:
        _close(node)


def test_box_jog_rigid_and_single_hand_hits_limit(ac_module):
    _reset_robot()
    node = _make_node(ac_module)
    try:
        seen = _capture(node)
        _enable_and_raise(ac_module, node)
        _lock(node)
        TL, TR = node._box_hands(node._last_q_target)
        # Box gemeinsam 3 cm hoch in kleinen Schritten (wie der Jog)
        for k in range(1, 16):
            _goal(node, "left", _shift(TL, dz=0.002 * k))
            _goal(node, "right", _shift(TR, dz=0.002 * k))
            _run(node, 0.05)
        _run(node, 1.0)
        TL1, TR1 = node._box_hands(node._last_q_target)
        assert TL1.translation[2] - TL.translation[2] > 0.02, "Box ist nicht gefahren"
        err = node._box_error(node._last_q_target)
        assert err[0] < 0.005 and err[1] < np.radians(2.0)
        assert not [s for s in seen if s["state"] == "limit"]
        # Nur die linke Hand 5 cm vor -> verzerrt -> Grenze, beide halten
        q_before = node._last_q_target.copy()
        for k in range(1, 26):
            _goal(node, "left", _shift(TL1, dx=0.002 * k))
            _run(node, 0.04)
        _run(node, 0.5)
        lim = [s for s in seen if s["state"] == "limit"]
        assert len(lim) == 1, seen
        assert lim[0]["side"] in ("left", "right", "beide")
        err = node._box_error(node._last_q_target)
        assert err[0] < 0.0056 and err[1] < np.radians(2.3)
        assert float(np.max(np.abs(node._last_q_target[7:14] - q_before[7:14]))) < 0.02
        # Zurueck auf die Box-Lage ist erlaubt (Fehler wird kleiner)
        _goal(node, "left", TL1)
        _run(node, 1.5)
        assert node._box_error(node._last_q_target)[0] < 0.005
    finally:
        _close(node)


def test_plan_moving_one_arm_rejected(ac_module):
    from std_msgs.msg import String
    _reset_robot()
    node = _make_node(ac_module)
    try:
        _enable_and_raise(ac_module, node)
        _lock(node)
        st = _cmd_status(node)
        q0 = node._last_q_target.copy()
        left = [-0.30, 0.45, 0.0, 0.40, 0.0, 0.0, 0.0]
        node._on_arm_command(String(data=json.dumps({"id": "eins", "type": "joints",
                                                     "left": left})))
        assert _run(node, 30.0, until=lambda: any(s.get("state") == "rejected" for s in st)), st
        rej = [s for s in st if s.get("state") == "rejected"][0]
        assert "Box" in rej.get("reason", "")
        _run(node, 0.3)
        assert float(np.max(np.abs(node._last_q_target - q0))) < 1e-3
        # gemeinsame Bewegung (beide Arme gleich hoch) ist ok
        _lock(node, False)
        node._on_arm_command(String(data=json.dumps({"id": "zwei", "type": "joints",
                                                     "left": left})))
        assert _run(node, 30.0, until=lambda: abs(node._last_q_target[0] - left[0]) < 0.03)
    finally:
        _close(node)


def test_estop_and_disable_unlock(ac_module):
    _reset_robot()
    node = _make_node(ac_module)
    try:
        seen = _capture(node)
        _enable_and_raise(ac_module, node)
        _lock(node)
        node._on_emergency_stop(_bool(True))
        assert not node._box_active and seen[-1]["state"] == "unlocked"
        assert "NOT-HALT" in seen[-1]["reason"]
        node._on_start(_bool(True))
        node._arms_controlled_callback(_bool(True))
        _run(node, 2.4)
        _lock(node)
        assert node._box_active
        node._arms_controlled_callback(_bool(False))
        assert not node._box_active and seen[-1]["state"] == "unlocked"
    finally:
        _close(node)


def test_walk_unlocks_and_lock_rejected_while_walking(ac_module):
    _reset_robot()
    node = _make_node(ac_module, walk_park_arms=False)
    try:
        seen = _capture(node)
        _enable_and_raise(ac_module, node)
        _lock(node)
        node._on_walk_mode(_bool(True))
        assert not node._box_active and seen[-1]["state"] == "unlocked"
        assert seen[-1]["reason"] == "GEHEN"
        _run(node, 0.5)
        if node.walk_mode:
            _lock(node)
            assert not node._box_active and seen[-1]["state"] == "rejected"
    finally:
        _close(node)
