#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""loco_sim: NOT-HALT wie am echten G1 (2026-12-03).

NOT-HALT -> Beine bleiben stehen (STAND haelt, WALK bremst mit cmd = 0 aus und
geht in den PD-STAND), gesperrt bis START; VOLL-NOTAUS -> DAMP. START nach einem
NOT-HALT im Stehen quittiert nur (kein Zuruecksetzen per HOLD). Sicherheitsnetz:
mehr als estop_walk_max_s Policy nach dem NOT-HALT -> DAMP.

Ohne DDS/MuJoCo: die Handler laufen auf einer Attrappe des Nodes. unitree_sdk2py
wird (falls nicht installiert) durch leere Module ersetzt, damit loco_sim
importierbar ist. Das Regelverhalten in MuJoCo prueft test_agile_walk_sim.py.
"""
import sys
import threading
import types

import numpy as np
import pytest

pytest.importorskip("rclpy")
from std_msgs.msg import Bool  # noqa: E402


def _stub_unitree(monkeypatch):
    try:
        import unitree_sdk2py  # noqa: F401
        return
    except ImportError:
        pass
    names = ["unitree_sdk2py", "unitree_sdk2py.core", "unitree_sdk2py.core.channel",
             "unitree_sdk2py.idl", "unitree_sdk2py.idl.unitree_hg",
             "unitree_sdk2py.idl.unitree_hg.msg", "unitree_sdk2py.idl.unitree_hg.msg.dds_",
             "unitree_sdk2py.idl.default", "unitree_sdk2py.utils", "unitree_sdk2py.utils.crc"]
    mods = {n: types.ModuleType(n) for n in names}
    ch = mods["unitree_sdk2py.core.channel"]
    ch.ChannelPublisher = ch.ChannelSubscriber = object
    ch.ChannelFactoryInitialize = lambda *a, **k: None
    mods["unitree_sdk2py.idl.unitree_hg.msg.dds_"].LowCmd_ = object
    mods["unitree_sdk2py.idl.unitree_hg.msg.dds_"].LowState_ = object
    mods["unitree_sdk2py.idl.default"].unitree_hg_msg_dds__LowCmd_ = object
    mods["unitree_sdk2py.utils.crc"].CRC = object
    for n, m in mods.items():
        monkeypatch.setitem(sys.modules, n, m)


@pytest.fixture()
def ls(monkeypatch):
    _stub_unitree(monkeypatch)
    monkeypatch.delitem(sys.modules, "g1pilot.navigation.loco_sim", raising=False)
    from g1pilot.navigation import loco_sim
    return loco_sim


class _Log:
    def __init__(self):
        self.msgs = []

    def warn(self, m):
        self.msgs.append(("warn", m))

    info = warn
    error = warn


class _Pub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg.data)


class _Param:
    def __init__(self, v):
        self.value = v


class _Policy:
    needs_arm_pose = False
    resets = 0

    def reset(self):
        self.resets += 1

    def scale_command(self, x, y, z):
        return np.array([x, y, z], dtype=np.float32)


def _node(ls, state, damp_legs=False):
    """Attrappe mit den echten LocoSim-Methoden (ohne Node.__init__/DDS)."""
    methods = {k: v for k, v in vars(ls.LocoSim).items()
               if callable(v) and not k.startswith("__")}
    methods.update(WAIST_YAW_SLEW=ls.LocoSim.WAIST_YAW_SLEW)
    Fake = type("FakeLoco", (), methods)
    n = Fake()
    log = _Log()
    params = {"estop_damp_legs": damp_legs, "estop_walk_max_s": 4.0,
              "walk_arm_wait": True, "walk_arm_timeout_s": 15.0}
    n.get_parameter = lambda name: _Param(params[name])
    n.get_logger = lambda: log
    n._lock = threading.Lock()
    n.state = state
    n.cmd = np.zeros(3, dtype=np.float32)
    n.low_state = object()
    n.settle = ls.SettleGate()
    n.tip = ls.TipDetector()
    n.balancer = ls.StandBalancer(0.02)
    n.stand_pose = ls.LEG_STAND_POSE.copy()
    n.walk_policy = n.rescue_policy = _Policy()
    n.arms_enabled_pub = _Pub()
    n._walk_pending = n._rescue = n._walk_after_rescue = n._fresh_walk = False
    n._fall_since = None
    n._estop = n._estop_full = False
    n._estop_walk_t0 = None
    n._estop_walk_s = 0.0
    n._waist_yaw_t = -1e9
    n._waist_walk_ok = True
    n._ps4_walk_t = -1e9
    return n, log


def test_estop_in_stand_keeps_standing_and_locks(ls):
    n, _ = _node(ls, ls.STAND)
    n._on_emergency(Bool(data=True))
    assert n.state == ls.STAND and n._estop
    assert n.arms_enabled_pub.sent == [False]
    # gesperrt: kein Wechsel, kein Gehbefehl
    n._on_start_walking(Bool(data=True))
    n._on_start_balancing(Bool(data=True))
    n._on_cmd_vel(types.SimpleNamespace(linear=types.SimpleNamespace(x=1.0, y=0.0),
                                        angular=types.SimpleNamespace(z=0.0)))
    assert n.state == ls.STAND and not n._walk_pending
    assert not np.any(n.cmd)


def test_estop_in_walk_brakes_to_stand(ls):
    n, _ = _node(ls, ls.WALK)
    n.cmd = np.array([0.8, 0.0, 0.0], dtype=np.float32)
    n._walk_pending = True
    n._on_emergency(Bool(data=True))
    assert n.state == ls.WALK               # bremst erst aus (SettleGate) ...
    assert n.settle.active and not np.any(n.cmd) and not n._walk_pending
    # ... START WALKING waehrend des Ausbremsens bricht das NICHT ab
    n._on_start_walking(Bool(data=True))
    assert n.settle.active


def test_estop_hold_and_damp_stay(ls):
    for st in (ls.HOLD, ls.DAMP):
        n, _ = _node(ls, st)
        n._on_emergency(Bool(data=True))
        assert n.state == st and n._estop


def test_estop_false_does_nothing(ls):
    n, _ = _node(ls, ls.STAND)
    n._on_emergency(Bool(data=False))
    n._on_full_emergency(Bool(data=False))
    assert n.state == ls.STAND and not n._estop and n.arms_enabled_pub.sent == []


def test_full_estop_damps_everything(ls):
    for st in (ls.HOLD, ls.STAND, ls.WALK):
        n, _ = _node(ls, st)
        n._on_full_emergency(Bool(data=True))
        n._on_emergency(Bool(data=True))     # Controller/GUI senden danach NOT-HALT
        assert n.state == ls.DAMP and n._estop and n._estop_full
        # START nach Voll-Notaus: wie bisher HOLD (zuruecksetzen)
        n._on_start(Bool(data=True))
        assert n.state == ls.HOLD and not n._estop and not n._estop_full


def test_estop_damp_legs_param_restores_old_behaviour(ls):
    n, _ = _node(ls, ls.STAND, damp_legs=True)
    n._on_emergency(Bool(data=True))
    assert n.state == ls.DAMP


def test_start_after_estop_only_acknowledges_when_standing(ls):
    n, _ = _node(ls, ls.STAND)
    n._on_emergency(Bool(data=True))
    n._on_start(Bool(data=True))            # quittieren: bleibt stehen
    assert n.state == ls.STAND and not n._estop
    n._on_start_walking(Bool(data=True))    # jetzt wieder frei
    assert n.state == ls.WALK
    n._on_start(Bool(data=True))            # ohne NOT-HALT: wie immer HOLD
    assert n.state == ls.HOLD
    # Zweimal START (GUI »Roboter zuruecksetzen« nach NOT-HALT) -> HOLD
    n, _ = _node(ls, ls.STAND)
    n._on_emergency(Bool(data=True))
    n._on_start(Bool(data=True))
    n._on_start(Bool(data=True))
    assert n.state == ls.HOLD


def test_safety_net_damps_after_cumulative_walk(ls):
    n, _ = _node(ls, ls.WALK)
    n._on_emergency(Bool(data=True))
    t = 100.0
    for _ in range(150):                    # 3 s WALK
        n._estop_watch(t)
        t += 0.02
    assert n.state == ls.WALK
    n.state = ls.STAND                      # kurz im PD ...
    for _ in range(50):
        n._estop_watch(t)
        t += 0.02
    n.state = ls.WALK                       # ... Abfangen: Zeit summiert weiter
    for _ in range(60):
        n._estop_watch(t)
        t += 0.02
    assert n.state == ls.DAMP
    assert n.arms_enabled_pub.sent[-1] is False


def test_no_net_without_estop(ls):
    n, _ = _node(ls, ls.WALK)
    t = 0.0
    for _ in range(1000):                   # 20 s normal laufen
        n._estop_watch(t)
        t += 0.02
    assert n.state == ls.WALK
