#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Regeltakt der Sim mit Umgebung (2026-12-04, "Sim langsam, Arm laeuft nach").

Gemessen in der Sim mit Umgebung A5 + Inspire: der arm_controller lief statt
250 Hz nur mit ~4 Hz, geplante Posen dauerten 5x so lang, der Controller-Jog
lief Sekunden nach. Drei Ursachen, je ein Test:

1. _on_scene_markers wartete bei JEDEM Szenen-Update (10 Hz) 0,2 s auf den
   TF-Frame 'map', den es ohne Navigation nie gibt -> Executor blockiert.
   Jetzt: Abfrage ohne Warten, Update wird uebersprungen.
2. Die Marker-Transformation je Marker (do_transform_pose_stamped, reines
   Python) ist durch ein SE3-Produkt ersetzt -- muss dasselbe Ergebnis geben.
3. sim_localization reichte rt/sportmodestate (500 Hz) 1:1 als /tf weiter;
   jetzt hoechstens max_rate_hz (50).

Braucht rclpy, tf2_ros, pinocchio (Sim-Image).
"""
import math
import time
import types

import numpy as np
import pytest

pin = pytest.importorskip("pinocchio")
rclpy = pytest.importorskip("rclpy")
tf2_ros = pytest.importorskip("tf2_ros")
tf2_geometry_msgs = pytest.importorskip("tf2_geometry_msgs")

from geometry_msgs.msg import PoseStamped, TransformStamped  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402

from g1pilot.manipulation import arm_controller as acm  # noqa: E402
from g1pilot.navigation import scene_markers as sm  # noqa: E402


class _Log:
    def __init__(self):
        self.warns = []

    def warn(self, msg, **kw):
        self.warns.append(msg)

    warning = warn

    def info(self, msg, **kw):
        pass


def _box_marker(i, pos, quat_wxyz, frame="map"):
    m = Marker()
    m.header.frame_id = frame
    m.ns = "obstacle"
    m.id = i
    m.type = Marker.CUBE
    m.action = Marker.ADD
    m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in pos)
    w, x, y, z = (float(v) for v in quat_wxyz)
    m.pose.orientation.w, m.pose.orientation.x = w, x
    m.pose.orientation.y, m.pose.orientation.z = y, z
    m.scale.x, m.scale.y, m.scale.z = 0.4, 0.3, 0.2
    m.text = f"box_{i}"
    return m


def _fake_controller(buffer):
    got = {}
    fake = types.SimpleNamespace(
        frame="pelvis", tf_buffer=buffer, _log=_Log(),
        _set_environment=lambda objs: got.setdefault("objs", objs))
    fake.get_logger = lambda: fake._log
    return fake, got


def _rand_quat(rng):
    q = rng.normal(size=4)
    return q / np.linalg.norm(q)


def test_missing_map_frame_does_not_block():
    """Ohne 'map' im TF-Baum kehrt das Szenen-Update sofort zurueck."""
    buf = tf2_ros.Buffer()
    fake, got = _fake_controller(buf)
    msg = MarkerArray(markers=[_box_marker(i, (1.0 + i, 0.0, 0.5), (1, 0, 0, 0))
                               for i in range(5)])
    if not any(sm.is_collision_marker(m) for m in msg.markers):
        pytest.skip("Testmarker zaehlt nicht als Kollisionsobjekt")
    t0 = time.perf_counter()
    for _ in range(10):
        acm.ArmController._on_scene_markers(fake, msg)
    dt = time.perf_counter() - t0
    assert dt < 0.1, f"10 Updates ohne map-Frame dauerten {dt:.3f} s (blockiert)"
    assert "objs" not in got          # Update uebersprungen, nichts gesetzt
    assert fake._log.warns            # und gemeldet


def test_marker_transform_matches_tf2():
    """SE3-Produkt == do_transform_pose_stamped (alt) fuer beliebige Posen."""
    rng = np.random.default_rng(7)
    buf = tf2_ros.Buffer()
    ts = TransformStamped()
    ts.header.frame_id = "pelvis"
    ts.child_frame_id = "map"
    ts.transform.translation.x, ts.transform.translation.y, ts.transform.translation.z = (
        0.3, -1.2, -0.79)
    qt = _rand_quat(rng)
    ts.transform.rotation.w, ts.transform.rotation.x = float(qt[0]), float(qt[1])
    ts.transform.rotation.y, ts.transform.rotation.z = float(qt[2]), float(qt[3])
    buf.set_transform_static(ts, "test")
    fake, got = _fake_controller(buf)

    markers = [_box_marker(i, tuple(rng.uniform(-2, 2, 3)), tuple(_rand_quat(rng)))
               for i in range(20)]
    msg = MarkerArray(markers=markers)
    if not all(sm.is_collision_marker(m) for m in markers):
        pytest.skip("Testmarker zaehlt nicht als Kollisionsobjekt")
    acm.ArmController._on_scene_markers(fake, msg)
    objs = got["objs"]
    assert len(objs) == len(markers)

    tf = buf.lookup_transform("pelvis", "map", rclpy.time.Time())
    for m, o in zip(markers, objs):
        ps = PoseStamped()
        ps.header = m.header
        ps.pose = m.pose
        ref = tf2_geometry_msgs.do_transform_pose_stamped(ps, tf).pose
        p = ref.position
        assert np.allclose(o["pos"], [p.x, p.y, p.z], atol=1e-9)
        q_ref = np.array([ref.orientation.w, ref.orientation.x,
                          ref.orientation.y, ref.orientation.z])
        q_new = np.array(o["quat"])
        # q und -q sind dieselbe Drehung
        assert min(np.linalg.norm(q_ref - q_new), np.linalg.norm(q_ref + q_new)) < 1e-9
        assert o["name"] == f"box_{m.id}"


def test_se3_helper_zero_and_unnormalized_quat():
    T = acm._se3_from_quat_pos((0, 0, 0, 0), (1, 2, 3))
    assert np.allclose(T.rotation, np.eye(3))
    T2 = acm._se3_from_quat_pos((2, 0, 0, 2), (0, 0, 0))     # 90 Grad um z, nicht normiert
    assert np.allclose(T2.rotation @ [1, 0, 0], [0, 1, 0], atol=1e-12)


def test_sim_localization_rate_limited():
    """rt/sportmodestate mit 500 Hz -> Odometrie/TF hoechstens max_rate_hz."""
    from g1pilot.navigation import sim_localization as sl

    sent = {"odom": 0, "tf": 0}
    node = sl.SimLocalization.__new__(sl.SimLocalization)
    node.map_frame, node.odom_frame, node.base_frame = "map", "odom_unitree", "base_link"
    node.publish_tf = True
    node._quat = (1.0, 0.0, 0.0, 0.0)
    node._min_dt = 1.0 / 50.0
    node._last_pub = -1e9
    node.pub_odom = types.SimpleNamespace(publish=lambda m: sent.__setitem__("odom", sent["odom"] + 1))
    node.tf_broadcaster = types.SimpleNamespace(
        sendTransform=lambda t: sent.__setitem__("tf", sent["tf"] + 1))
    clock = types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: rclpy.time.Time().to_msg()))
    node.get_clock = lambda: clock
    msg = types.SimpleNamespace(position=[0.1, 0.2, 0.7], velocity=[0.0, 0.0, 0.0])

    t_end = time.monotonic() + 0.5
    n_in = 0
    while time.monotonic() < t_end:
        sl.SimLocalization._on_highstate(node, msg)
        n_in += 1
        time.sleep(0.002)                      # ~500 Hz wie die Sim-Bruecke
    assert n_in > 100
    assert 10 <= sent["tf"] <= 30, sent        # 0,5 s x 50 Hz = 25 (+1)
    assert sent["odom"] == sent["tf"]
