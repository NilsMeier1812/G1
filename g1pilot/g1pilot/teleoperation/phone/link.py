#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Handy-Bedienung in der Demo-GUI: Gateway + Bluetooth starten, Befehle des
Handys mit DENSELBEN Methoden ausfuehren wie die Knoepfe der PC-GUI, Status
fuers Handy zusammenstellen, Kopplung/Steuerhoheit am PC.

In der Demo-GUI immer dabei (G1_PHONE=0 schaltet es ganz ab). Bluetooth
startet aber erst, wenn jemand oben auf »Handy« klickt: ohne Dongle gibt es
beim normalen Start keine Fehlermeldung, und erst der Klick sucht den
BlueZ-Adapter. Fehlt er, steht im Handy-Fenster ein verstaendlicher Hinweis
und »Bluetooth erneut versuchen«.

  G1_PHONE              1 = Handy-Knopf in der Demo-GUI (Default), 0 = ganz aus
  G1_PHONE_BT_ADAPTER   auto (Default: Dongle ohne Controller) | hciN | MAC des Dongles
  G1_PHONE_BT_NAME      Name beim Werben (Default "G1 SIM" / "G1 REAL")
  G1_PHONE_BT_ENCRYPT   1 = zusaetzlich BLE-Kopplung verlangen (Default 0)
  G1_PHONE_VIEW_ESTOP   1 = auch Ansicht-Handys duerfen NOT-HALT (Default 1)
  G1_PHONE_STORE        Geraeteliste (Default ~/.config/g1pilot/phone_devices.json)
  G1_PHONE_WEB_URL      Adresse der Handy-Seite fuer QR-Code/Text im Handy-Fenster
                        (Default https://nilsmeier1812.github.io/G1/)

Verbindungsverlust oder entzogene Steuerhoheit bricht eine vom Handy
gestartete Bewegung (Ablauf, Sichere Pose, Grundstellung) ab.
"""

import json
import os
import time

from PyQt6.QtCore import QTimer, Qt
from PyQt6.QtGui import QColor, QImage, QPainter, QPixmap
from PyQt6.QtWidgets import (
    QApplication, QDialog, QVBoxLayout, QHBoxLayout, QLabel, QPushButton, QListWidget,
    QListWidgetItem, QScrollArea, QWidget,
)

from g1pilot.utils.qr_code import qr_matrix
from g1pilot.utils.ui_icons import icon, set_icon
from g1pilot.teleoperation import dialog_style as DS
from g1pilot.teleoperation import status_line
from g1pilot.teleoperation.phone import gateway as G

TICK_MS = 50
STATUS_MS = 200          # 5 Hz -> STATUS_MAX_LAG 5 ~ 1 s
CATALOG_MS = 2000        # Posenliste neu lesen (Datei; neue Posen auch vom PC)
POSE_COMPONENTS = ("left_arm", "right_arm", "left_hand", "right_hand")   # Maske "1111"
HAND_ARGS = {"open": (None, "open"), "close": (None, "close"),
             "left_open": ("left", "open"), "left_close": ("left", "close"),
             "right_open": ("right", "open"), "right_close": ("right", "close")}


WEB_URL_DEFAULT = "https://nilsmeier1812.github.io/G1/"   # GitHub Pages, .github/workflows/phone-pages.yml
QR_QUIET = 4             # Ruhezone in Modulen (Norm: mindestens 4)


def web_url():
    """Adresse der Handy-Seite (QR-Code + Text im Handy-Fenster)."""
    return os.environ.get("G1_PHONE_WEB_URL", "").strip() or WEB_URL_DEFAULT


def qr_pixmap(text, px=190):
    """QR-Code als QPixmap: schwarz auf weiss mit Ruhezone, ganzzahlig skaliert
    (scharfe Kanten, auch auf dunklem Dialog gut scanbar). Groesse <= px."""
    m = qr_matrix(text)
    n = len(m) + 2 * QR_QUIET
    scale = max(1, px // n)
    img = QImage(n * scale, n * scale, QImage.Format.Format_RGB32)
    img.fill(QColor("#ffffff"))
    p = QPainter(img)
    for y, row in enumerate(m):
        for x, dark in enumerate(row):
            if dark:
                p.fillRect((x + QR_QUIET) * scale, (y + QR_QUIET) * scale, scale, scale,
                           QColor("#000000"))
    p.end()
    return QPixmap.fromImage(img)


def enabled():
    return os.environ.get("G1_PHONE", "1").strip().lower() in ("1", "true", "yes", "on")


def _env_flag(name, default):
    return os.environ.get(name, default).strip().lower() in ("1", "true", "yes", "on")


def attach(gui, start_ble=False):
    """In DemoGUI.__init__ aufgerufen. -> PhoneLink oder None (aus).
    Bluetooth startet erst beim Klick auf »Handy« (start_bluetooth)."""
    if not enabled():
        return None
    return PhoneLink(gui, start_ble=start_ble)


class PhoneLink:
    def __init__(self, gui, start_ble=False, gateway=None):
        self.gui = gui
        node = gui.node
        log = lambda t: node.get_logger().info(t)   # noqa: E731
        self.gw = gateway or G.PhoneGateway(
            estop_for_view=_env_flag("G1_PHONE_VIEW_ESTOP", "1"), log=log)
        if self.gw.timing is None:
            from g1pilot.teleoperation.phone.timing_log import TimingLog
            self.gw.timing = TimingLog()      # schreibt nur im Handy-Messmodus (?mess)
        self._current = None
        name = os.environ.get("G1_PHONE_BT_NAME") or ("G1 SIM" if gui.sim_mode else "G1 REAL")
        # Erst hier laden: dbus_next beim Import der Demo-GUI liess in Tests alte GUI-Timer weiterlaufen.
        from g1pilot.teleoperation.phone.ble_server import BleServer
        self.ble = BleServer(self.gw, adapter=os.environ.get("G1_PHONE_BT_ADAPTER", "auto"),
                             name=name, encrypt=_env_flag("G1_PHONE_BT_ENCRYPT", "0"), log=log)
        self._phone_motion = False      # Bewegung vom Handy gestartet, laeuft evtl. noch
        self._ble_state = None
        self.dialog = None
        self._ble_wanted = False         # erst nach Klick auf »Handy«
        if start_ble:
            self.start_bluetooth()
        self._tick_timer = QTimer(gui)
        self._tick_timer.timeout.connect(self.tick)
        self._tick_timer.start(TICK_MS)
        self._status_timer = QTimer(gui)
        self._status_timer.timeout.connect(self.publish_status)
        self._status_timer.start(STATUS_MS)
        self._catalog_timer = QTimer(gui)
        self._catalog_timer.timeout.connect(self.refresh_catalog)
        self._catalog_timer.start(CATALOG_MS)
        self.refresh_catalog()
        btn = gui.btn_phone
        self._btn_css = btn.styleSheet()
        btn.setVisible(True)
        btn.clicked.connect(self.show_dialog)
        self._update_button()

    def start_bluetooth(self):
        """BlueZ-Adapter suchen und werben (Hintergrund-Thread). Mehrfach
        aufrufbar; nach einem Fehler startet es neu."""
        self._ble_wanted = True
        self._ble_state = None          # Fehler danach wieder in der Statuszeile
        if not self.ble.running:
            self.gui._status("Handy-Bluetooth: suche Bluetooth-Adapter …", "#4fc3f7")
            self.ble.start()
        self._update_button()

    def stop(self):
        self._tick_timer.stop()
        self._status_timer.stop()
        self._catalog_timer.stop()
        self.ble.stop()

    # ── Takt ────────────────────────────────────────────────────────────
    def tick(self):
        actions, events = self.gw.tick()
        for kind, text in events:
            self._on_event(kind, text)
        for a in actions:
            self._execute(a)
        g = self.gui
        if self._phone_motion and not g.seq.active:
            self._phone_motion = False
        if self._ble_wanted and self.ble.state != self._ble_state:
            self._ble_state = self.ble.state
            if self._ble_state.startswith("Fehler"):
                g._status(f"Handy-Bluetooth: {self._ble_state[len('Fehler: '):]}", "#ffb300")
            elif self._ble_state.startswith("wirbt"):
                g._status(f"Handy-Bluetooth bereit: {self._ble_state}", "#4fc3f7")
            if self.dialog is not None:
                self.dialog.refresh()
        self._update_button()

    def _on_event(self, kind, text):
        g = self.gui
        if kind in ("control_lost", "disconnected") and self._phone_motion:
            self._phone_motion = False
            g._cancel()
            text += " Vom Handy gestartete Bewegung abgebrochen."
        color = "#ef5350" if kind in ("control_lost", "disconnected", "pair_failed") else "#4fc3f7"
        g._status(f"Handy: {text}", color)
        if self.dialog is not None:
            self.dialog.refresh()

    def _update_button(self):
        connected, name, role, ctl = self.gw.state()
        b = self.gui.btn_phone
        if ctl:
            text, color = f"{name} bedient", "#ffb300"
        elif connected:
            text, color = f"{name}", "#4fc3f7"
        else:
            text, color = "Handy", None
        if text != b.text():
            b.setText(text)
            b.setStyleSheet(self._btn_css + (f" QPushButton {{ color:{color}; }}" if color else ""))
            set_icon(b, "smartphone", color or "#dddddd", 16)
        b.setToolTip(f"Handy-Zugang (Bluetooth): {self.ble.state}" if self._ble_wanted
                     else "Handy-Zugang: Klick startet Bluetooth und zeigt die Kopplung")

    # ── Befehle ─────────────────────────────────────────────────────────
    def _execute(self, a):
        action, arg, who, cid = a["action"], a["arg"], a["name"], a["id"]
        self._current = a
        try:
            ok, text = getattr(self, f"_do_{action}")(arg)
        except Exception as e:  # noqa: BLE001
            ok, text = False, f"Fehler: {e}"
        finally:
            self._current = None
        self.gw.result(cid, ok, text)
        self.gui.node.get_logger().info(f"Handy »{who}«: {action} {arg or ''} -> {text}")
        if action != "estop":       # NOT-HALT setzt seine eigene Statuszeile
            self.gui._status(f"Handy »{who}«: {text}", "#4fc3f7" if ok else "#ffb300")
        else:
            self.gui._status(f"NOT-HALT vom Handy »{who}« — Arme weich, Roboter bleibt stehen.",
                             "#ef5350")

    def _do_estop(self, _arg):
        self._phone_motion = False
        t_exec = time.monotonic() * 1000.0
        self.gui.emergency_stop()
        a = self._current
        if a is not None and a.get("t_rx") and self.gw.timing is not None:
            self.gw.timing.row(art="estop", aktion="estop", id=a["id"], rx_wall_ms=a["t_rx"][0],
                               rx_mono_ms=a["t_rx"][1], exec_mono_ms=t_exec,
                               pub_mono_ms=time.monotonic() * 1000.0)
        return True, "NOT-HALT ausgelöst."

    def _do_cancel(self, _arg):
        self._phone_motion = False
        self.gui._cancel()
        return True, "Bewegung gestoppt."

    def _do_ack(self, _arg):
        g = self.gui
        if g.sim_mode:
            if not g._estop_unacked:
                return False, "Kein NOT-HALT zu quittieren."
            n = g.node
            n.publish_bool(n.pub_start, True)
            g._estop_unacked = False
            g._estop_shown = False
            g._status("NOT-HALT quittiert — oben einen Modus wählen.", "#aaa")
            return True, "NOT-HALT quittiert."
        if g.started:
            return False, "Schon gestartet — nichts zu quittieren."
        was_estop = g._estop_shown
        g._start_robot()
        return True, "NOT-HALT quittiert." if was_estop else "Gestartet."

    def _do_loco(self, step):
        g = self.gui
        if g.sim_mode:
            return False, "Startleiste gibt es nur am echten G1."
        if step not in status_line.START_STEPS:
            return False, "Unbekannter Schritt."
        n = g.node
        age = None if n.onboard_t is None else time.monotonic() - n.onboard_t
        if not status_line.start_buttons(n.onboard, age)[step][0]:
            return False, f"{status_line.START_LABEL[step]} ist gerade gesperrt."
        g._start_step(step, confirmed=True)
        return True, f"{status_line.START_LABEL[step]} angefordert."

    def _do_mode(self, mode):
        g = self.gui
        from g1pilot.teleoperation.demo_gui import WALK, MANIP, MODE_TITLE
        target = {"walk": WALK, "grasp": MANIP}.get(mode)
        if target is None:
            return False, "Unbekannter Modus."
        if not g.started:
            return False, "Erst starten bzw. NOT-HALT quittieren."
        if target in (g.mode, g.pending):
            return True, f"{MODE_TITLE[target]} ist schon gewählt."
        g.request_mode(target)
        if target not in (g.mode, g.pending):
            return False, g.status.text()
        return True, f"{MODE_TITLE[target]} gewählt."

    def _need_grasp(self):
        from g1pilot.teleoperation.demo_gui import MANIP
        g = self.gui
        return g.mode == MANIP and g.pending is None

    def _do_hand(self, arg):
        if arg not in HAND_ARGS:
            return False, "Unbekannter Hand-Befehl."
        if not self._need_grasp():
            return False, "Hände nur im Modus GREIFEN."
        side, action = HAND_ARGS[arg]
        self.gui.manip_panel.hand_panel.hand_action(side, action)
        who = "Hände" if side is None else ("Hand links" if side == "left" else "Hand rechts")
        return True, f"{who} {'öffnen' if action == 'open' else 'schließen'}."

    def _do_seq(self, name):
        if not self._need_grasp():
            return False, "Abläufe nur im Modus GREIFEN."
        if name not in [label for label, _ in self.gui._sequences()]:
            return False, f"Ablauf »{name}« nicht gefunden."
        if not self.gui.run_sequence(name):
            return False, self.gui.status.text()
        self._phone_motion = True
        return True, f"Ablauf »{name}« gestartet."

    def _do_seq_next(self, _arg):
        if not self._need_grasp():
            return False, "Nur im Modus GREIFEN."
        if not self.gui.sequence_next():
            return False, "Kein Ablauf wartet auf »Weiter«."
        self._phone_motion = True
        return True, "Nächster Schritt."

    def _do_seq_mode(self, mode):
        from g1pilot.teleoperation import sequence_runner as sr
        if mode not in sr.MODE_TITLE:
            return False, "Unbekannter Ablauf-Modus."
        self.gui.set_sequence_mode(mode)
        return True, f"Abläufe: {sr.MODE_TITLE[mode]}."

    def _do_safe(self, _arg):
        if not self._need_grasp():
            return False, "Nur im Modus GREIFEN."
        g = self.gui
        g._safe_pose()
        if g.current_pose is None:
            return False, g.status.text()
        self._phone_motion = True
        return True, "Sichere Pose wird angefahren."

    def _do_home(self, _arg):
        if not self._need_grasp():
            return False, "Nur im Modus GREIFEN."
        self.gui._home()
        return True, "Arme fahren in Grundstellung."

    def _do_pose(self, name):
        if not self._need_grasp():
            return False, "Posen nur im Modus GREIFEN."
        self.refresh_catalog()
        if not name or name not in self.gw.catalog_names():
            return False, f"Pose »{name}« nicht gefunden."
        g = self.gui
        if not g.run_poses([name]):
            return False, g.status.text()
        self._phone_motion = True
        return True, f"Pose »{name}« wird angefahren."

    def _do_move(self, name):
        """Relative Bewegung (pose_store "moves") von der aktuellen Hand aus."""
        if not self._need_grasp():
            return False, "Bewegungen nur im Modus GREIFEN."
        store = self.gui._pose_store()
        if not name or store is None or store.get_move(name) is None:
            return False, f"Bewegung »{name}« nicht gefunden."
        g = self.gui
        if not g.run_poses([{"move": name}], name):
            return False, g.status.text()
        self._phone_motion = True
        return True, f"Bewegung »{name}« läuft."

    def _do_pose_save(self, arg):
        """arg = "maske|kategorie|ablauf|name" (Seite v5+) oder "maske|kategorie|name",
        maske = 4 Ziffern 0/1 in POSE_COMPONENTS-Folge, ablauf leer = nicht anhaengen.
        Speichert die aktuelle Haltung wie »Pose speichern …« der PC-GUI (mit Quittung)."""
        if not self._need_grasp():
            return False, "Posen speichern nur im Modus GREIFEN."
        parts = str(arg).split("|", 3)
        if len(parts) == 4:
            mask, category, sequence, name = parts
        elif len(parts) == 3:
            (mask, category, name), sequence = parts, ""
        else:
            return False, "Ungültige Angaben."
        name, category, sequence = name.strip()[:40], category.strip()[:40], sequence.strip()[:40]
        comps = [c for c, bit in zip(POSE_COMPONENTS, mask) if bit == "1"]
        if not name:
            return False, "Bitte einen Namen eingeben."
        if not comps:
            return False, "Mindestens Arm oder Hand wählen."
        if sequence and sequence not in [n for n, _ in self.gui._sequences()]:
            return False, f"Ablauf »{sequence}« nicht gefunden."
        from g1pilot.teleoperation.demo_gui import DEMO_CATEGORY
        data = {"name": name, "category": category or DEMO_CATEGORY, "components": comps}
        if sequence:
            data["sequence"] = sequence
        self.gui.request_pose_save(data)
        # Ergebnis (Quittung des arm_controller) steht danach in der Statuszeile.
        QTimer.singleShot(1600, self.refresh_catalog)
        return True, (f"Pose »{name}« wird gespeichert"
                      + (f" und an »{sequence}« angehängt." if sequence else "."))

    def refresh_catalog(self):
        try:
            store = self.gui._pose_store()
            seqs = self.gui._sequences()
            self.gw.set_catalog(store.list_grouped() if store is not None else {},
                                sequences=[n for n, names in seqs if names],
                                empty=[n for n, names in seqs if not names],
                                moves=list(store.list_moves()) if store is not None else [])
        except Exception as e:  # noqa: BLE001
            self.gui.node.get_logger().warn(f"Handy-Posenliste: {e}")

    # ── Status fuers Handy ──────────────────────────────────────────────
    def snapshot(self):
        g, n = self.gui, self.gui.node
        from g1pilot.teleoperation.demo_gui import WALK, MANIP
        key = {WALK: "walk", MANIP: "grasp", None: None}
        st = {
            "sim": g.sim_mode,
            "started": bool(g.started),
            "estop": bool(g._estop_shown),
            "ack": bool(g._estop_unacked if g.sim_mode else (not g.started)),
            "mode": key.get(g.mode),
            "pend": key.get(g.pending),
            "txt": g.status.text()[:160],
            "col": getattr(g, "_status_color", "#aaa"),
            "busy": g.seq.active,
            "sm": g.seq.mode,
        }
        if g.seq.active:
            # Ablauf: Zustand, Name, Schritt i/n (Handy: »Weiter« beim Warten).
            st["seq"] = {"s": g.seq.state, "n": (g.seq.label or "")[:40],
                         "i": g.seq.index + 1, "t": g.seq.total}
        if not g.sim_mode:
            now = time.monotonic()
            age = None if n.onboard_t is None else now - n.onboard_t
            st["info"] = g.info_onboard.text()[:120]
            st["loco"] = {s: bool(v[0]) for s, v in status_line.start_buttons(n.onboard, age).items()}
        pad = self._pad_status(time.monotonic())
        if pad is not None:
            st["pad"] = pad
        tmp = self._temp_status(time.monotonic())
        if tmp is not None:
            st["tmp"] = tmp
        return st

    def _pad_status(self, now):
        """Controller fuers Handy: Art (Verschieben/Drehen/Gehen/Hüfte), Tempo, Hand.
        k = arm | walkmode | walking | waist | estop | off. Gleiche Reihenfolge wie
        status_line.ps4_text, deren Zeile als t/c mitkommt."""
        n = self.gui.node
        age = None if n.ps4_t is None else now - n.ps4_t
        res = status_line.ps4_text(n.ps4, age, sim=self.gui.sim_mode, walk=n.ps4walk,
                                   device=n.ps4dev)
        if res is None:
            return None
        ps, walk = n.ps4 or {}, n.ps4walk or {}
        out = {"n": status_line.controller_label(n.ps4dev), "t": res[0], "c": res[1]}
        if age is None or age > status_line.STALE_S or not ps.get("connected"):
            out["k"] = "off"
        elif ps.get("estop") or ps.get("full_estop") or ps.get("full_arming"):
            out["k"] = "estop"
        elif walk.get("active") and not walk.get("estop"):
            out.update(k="walking", sp=walk.get("speed", ""))
        elif ps.get("arms_locked"):
            out.update(k="walkmode", sp=walk.get("speed", ""))
        elif ps.get("waist_mode"):
            out["k"] = "waist"
        else:
            from g1pilot.teleoperation.ps4_arm_teleop import MODE_LABEL, SELECTION_LABEL
            sel = ps.get("selection", "")
            speed = ps.get("speed", "")
            if ps.get("speed_req") not in (None, speed):
                speed += " (max.)"
            out.update(k="arm", jm=MODE_LABEL.get(ps.get("mode"), ps.get("mode", "")),
                       sp=speed, sel=SELECTION_LABEL.get(sel, sel.upper()))
        return out

    def _temp_status(self, now):
        """Real: heissester Motor + Maximum je Gruppe, Stufe ok/warn/crit."""
        n = self.gui.node
        if self.gui.sim_mode or n.temps is None:
            return None
        from g1pilot.utils import g1_temperature as g1t
        if g1t.is_stale(n.temps_t, now):
            return {"old": True}
        warn, crit = g1t.thresholds()
        idx, top = g1t.hottest(n.temps)
        return {"max": [g1t.motor_label(idx), round(top), g1t.level(top, warn, crit)],
                "g": [[g["title"], round(g["max"]), g1t.level(g["max"], warn, crit)]
                      for g in g1t.group_summary(n.temps)]}

    def publish_status(self):
        try:
            self.gw.publish_status(self.snapshot())
        except Exception as e:  # noqa: BLE001
            self.gui.node.get_logger().warn(f"Handy-Status: {e}")

    # ── Dialog am PC ────────────────────────────────────────────────────
    def show_dialog(self):
        self.start_bluetooth()
        if self.dialog is None:
            self.dialog = PhoneDialog(self)
        self.dialog.refresh()
        self.dialog.show()
        self.dialog.raise_()


class PhoneDialog(QDialog):
    """Kopplung, Geraeteliste, Bedienung zurueckholen (Karten-Look, dialog_style)."""

    def __init__(self, link):
        super().__init__(link.gui)
        self.link = link
        self.setWindowTitle("Handy-Zugang")
        self.setMinimumWidth(560)
        self.setStyleSheet(DS.DIALOG_CSS)
        self.resize(600, 900)
        # Inhalt in einer Scroll-Flaeche: kleine Bildschirme scrollen statt zu quetschen
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.Shape.NoFrame)
        body = QWidget()
        body.setObjectName("dbody")
        scroll.setWidget(body)
        outer.addWidget(scroll)
        lay = QVBoxLayout(body)
        lay.setContentsMargins(20, 18, 20, 18)
        lay.setSpacing(12)

        head = QHBoxLayout()
        head.setSpacing(14)
        head.addWidget(DS.icon_box("smartphone", DS.ACCENT, 24, 46))
        col = QVBoxLayout()
        col.setSpacing(2)
        t = QLabel("Handy-Zugang")
        t.setStyleSheet("font-size:20px; font-weight:800;")
        col.addWidget(t)
        s = QLabel("Android-Handy per Bluetooth: ansehen oder bedienen. "
                   "NOT-HALT geht vom Handy immer.")
        s.setWordWrap(True)
        s.setStyleSheet(f"color:{DS.MUTED}; font-size:13px;")
        col.addWidget(s)
        head.addLayout(col, 1)
        lay.addLayout(head)

        # Verbindung
        box, cl = DS.card("Verbindung", "bluetooth", DS.ACCENT)
        row = QHBoxLayout()
        row.setSpacing(10)
        self.state_dot = DS.dot(DS.MUTED)
        row.addWidget(self.state_dot, 0, Qt.AlignmentFlag.AlignTop)
        self.lbl_state = QLabel()
        self.lbl_state.setWordWrap(True)
        self.lbl_state.setStyleSheet("font-size:14px;")
        row.addWidget(self.lbl_state, 1)
        cl.addLayout(row)
        btns = QHBoxLayout()
        self.btn_retry = QPushButton("Bluetooth erneut versuchen")
        set_icon(self.btn_retry, "refresh-cw", DS.FG, 16)
        self.btn_retry.clicked.connect(lambda: (link.start_bluetooth(), self.refresh()))
        self.btn_retry.setVisible(False)
        btns.addWidget(self.btn_retry)
        self.btn_revoke = DS.kind(QPushButton("Bedienung zurückholen"), "warn")
        set_icon(self.btn_revoke, "rotate-ccw", DS.FG, 16)
        self.btn_revoke.setToolTip("Das Handy darf danach nur noch ansehen (und NOT-HALT).")
        self.btn_revoke.clicked.connect(lambda: (link.gw.revoke_control(), self.refresh()))
        btns.addWidget(self.btn_revoke)
        btns.addStretch(1)
        cl.addLayout(btns)
        lay.addWidget(box)

        # Handy-Seite (fuer neue Benutzer: QR-Code statt Adresse abtippen)
        box, cl = DS.card("Handy-Seite öffnen", "qr-code", DS.ACCENT,
                          "Für neue Handys: einmal scannen, danach läuft die Seite offline.")
        url = web_url()
        row = QHBoxLayout()
        row.setSpacing(16)
        self.lbl_qr = QLabel()
        self.lbl_qr.setObjectName("phone_qr")
        try:
            self.lbl_qr.setPixmap(qr_pixmap(url))
            self.lbl_qr.setToolTip(url)
            self.lbl_qr.setStyleSheet("background:#ffffff; border-radius:8px;")
        except ValueError:
            self.lbl_qr.setVisible(False)          # Adresse zu lang: nur Text
        row.addWidget(self.lbl_qr, 0, Qt.AlignmentFlag.AlignTop)
        col = QVBoxLayout()
        col.setSpacing(8)
        steps = QLabel(
            "1. QR-Code mit der Kamera des Android-Handys scannen und in <b>Chrome</b> öffnen.<br>"
            "2. Chrome-Menü → <b>Zum Startbildschirm hinzufügen</b>.<br>"
            "3. Hier unten <b>Als Bediener koppeln</b> und den Code am Handy eingeben.")
        steps.setWordWrap(True)
        steps.setTextFormat(Qt.TextFormat.RichText)
        steps.setStyleSheet("font-size:13px;")
        col.addWidget(steps)
        self.lbl_url = QLabel(url)
        self.lbl_url.setObjectName("phone_url")
        self.lbl_url.setWordWrap(True)
        self.lbl_url.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.lbl_url.setStyleSheet(
            f"color:{DS.ACCENT}; font-family:monospace; font-size:13px; padding:6px 8px;"
            "background:#16181b; border-radius:8px;")
        col.addWidget(self.lbl_url)
        crow = QHBoxLayout()
        self.btn_copy = DS.kind(QPushButton("Adresse kopieren"), "ghost")
        set_icon(self.btn_copy, "copy", DS.FG, 16)
        self.btn_copy.clicked.connect(self._copy_url)
        crow.addWidget(self.btn_copy)
        crow.addStretch(1)
        col.addLayout(crow)
        col.addStretch(1)
        row.addLayout(col, 1)
        cl.addLayout(row)
        lay.addWidget(box)

        # Koppeln
        box, cl = DS.card("Neues Handy koppeln", "plus", DS.OK,
                          "Code erscheint hier und wird am Handy eingegeben.")
        row = QHBoxLayout()
        row.setSpacing(10)
        self.btn_pair_op = DS.kind(QPushButton("Als Bediener koppeln"), "primary")
        set_icon(self.btn_pair_op, "smartphone", "#ffffff", 16)
        self.btn_pair_view = QPushButton("Nur Ansicht koppeln")
        set_icon(self.btn_pair_view, "eye", DS.FG, 16)
        self.btn_pair_op.clicked.connect(lambda: self._pair(G.ROLE_OPERATE))
        self.btn_pair_view.clicked.connect(lambda: self._pair(G.ROLE_VIEW))
        row.addWidget(self.btn_pair_op, 1)
        row.addWidget(self.btn_pair_view, 1)
        cl.addLayout(row)
        self.lbl_code = QLabel("")
        self.lbl_code.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl_code.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.lbl_code.setStyleSheet(
            f"color:{DS.WARN}; font-size:32px; font-weight:800; font-family:monospace;"
            "letter-spacing:3px; padding:12px; background:#16181b; border:1px dashed #5c4a1a;"
            "border-radius:12px;")
        self.lbl_code.setMinimumHeight(76)
        self.lbl_code.setVisible(False)
        cl.addWidget(self.lbl_code)
        self.lbl_hint = QLabel("")
        self.lbl_hint.setWordWrap(True)
        self.lbl_hint.setStyleSheet(f"color:{DS.MUTED}; font-size:13px;")
        cl.addWidget(self.lbl_hint)
        lay.addWidget(box)

        # Geraete
        box, cl = DS.card("Gekoppelte Handys", "shield-check", DS.FG)
        self.list = QListWidget()
        self.list.setFixedHeight(130)
        cl.addWidget(self.list)
        row = QHBoxLayout()
        row.addStretch(1)
        self.btn_remove = DS.kind(QPushButton("Ausgewähltes Handy entfernen"), "ghost")
        set_icon(self.btn_remove, "trash-2", DS.BAD, 16)
        self.btn_remove.clicked.connect(self._remove)
        row.addWidget(self.btn_remove)
        cl.addLayout(row)
        lay.addWidget(box)

        self._timer = QTimer(self)
        self._timer.timeout.connect(self.refresh)
        lay.addStretch(1)
        self._timer.start(500)

    def _copy_url(self):
        QApplication.clipboard().setText(self.lbl_url.text())
        self.btn_copy.setText("Kopiert")
        QTimer.singleShot(1500, lambda: self.btn_copy.setText("Adresse kopieren"))

    def _pair(self, role):
        code = self.link.gw.start_pairing(role)
        self.lbl_code.setText(code)
        self.lbl_code.setVisible(True)
        self.lbl_hint.setText(
            f"Code am Handy eingeben (Rolle: {G.ROLE_TITLE[role]}). Gilt "
            f"{int(G.PAIRING_TIMEOUT_S)} s und nur einmal. Der Code geht nie über Funk.")

    def _remove(self):
        item = self.list.currentItem()
        if item is not None:
            self.link.gw.remove_device(item.data(Qt.ItemDataRole.UserRole))
            self.refresh()

    def refresh(self):
        gw = self.link.gw
        connected, name, role, ctl = gw.state()
        ble = self.link.ble.state
        failed = ble.startswith("Fehler")
        if failed:
            ble = ble[len("Fehler: "):]
        elif ble == "startet":
            ble = "sucht Bluetooth-Adapter …"
        lines = [f"Bluetooth: {ble}"]
        self.btn_retry.setVisible(failed)
        self.lbl_state.setStyleSheet("color:%s; font-size:14px;" % (DS.WARN if failed else DS.FG))
        DS.set_dot(self.state_dot, DS.WARN if failed else DS.OK if ctl else
                   DS.ACCENT if connected else DS.MUTED)
        if connected:
            lines.append(f"Verbunden: {name} ({G.ROLE_TITLE[role]})"
                         + (" — bedient gerade" if ctl else ""))
        else:
            lines.append("Kein Handy verbunden.")
        self.lbl_state.setText("\n".join(lines))
        self.btn_revoke.setEnabled(ctl)
        if not gw.pairing_active and self.lbl_code.text():
            self.lbl_code.setText("")
            self.lbl_code.setVisible(False)
            self.lbl_hint.setText("Kopplung beendet.")
        devs = gw.list_devices()
        keys = [d["dev"] for d in devs]
        shown = [self.list.item(i).data(Qt.ItemDataRole.UserRole) for i in range(self.list.count())]
        if keys != shown:
            self.list.clear()
            for d in devs:
                it = QListWidgetItem(f"{d['name']}   ·   {G.ROLE_TITLE[d['role']]}")
                it.setIcon(icon("smartphone" if d["role"] == G.ROLE_OPERATE else "eye",
                                DS.MUTED, 18))
                it.setData(Qt.ItemDataRole.UserRole, d["dev"])
                self.list.addItem(it)
