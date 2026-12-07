#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Handy-Seite (web/app.js) im echten Chromium gegen das echte Gateway:
Web Bluetooth ist durch eine Attrappe ersetzt, die Writes/Reads an Python
weiterreicht (Zeilenpuffer + TX-Seiten wie im BLE-Server).

Prueft: Koppeln mit Code, Anmelden, Bedienung uebernehmen, Quittieren nur
per vollem Schieber, NOT-HALT, Sperre bei alten Daten, Seite verlassen ->
Bedienung abgegeben. Braucht playwright + Chromium, sonst uebersprungen."""
import functools
import http.server
import os
import threading

import pytest

sync_api = pytest.importorskip("playwright.sync_api")

from g1pilot.teleoperation.phone import gateway as G     # noqa: E402
from g1pilot.teleoperation.phone import protocol as P    # noqa: E402

WEB = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "g1pilot",
                                   "teleoperation", "phone", "web"))
SHOT_DIR = os.environ.get("G1_PHONE_SHOTS")    # optional: Bildschirmfotos ablegen

FAKE_BT = """
(() => {
  const mk = (uuid) => ({
    uuid,
    async writeValueWithResponse(d) {
      await window.pyWrite(Array.from(d instanceof Uint8Array ? d : new Uint8Array(d)));
    },
    async readValue() { return new DataView(new Uint8Array(await window.pyRead(uuid)).buffer); },
    async startNotifications() { return this; },
    addEventListener(t, fn) {     // Notify nachbilden: PC meldet laufend neue Staende
      if (t === "characteristicvaluechanged") setInterval(fn, 150);
    },
  });
  const svc = { async getCharacteristic(u) { return mk(u); } };
  const dev = {
    gatt: { connected: true, async connect() { return { async getPrimaryService() { return svc; } }; },
            disconnect() {} },
    addEventListener() {},
  };
  Object.defineProperty(navigator, "bluetooth", { value: { async requestDevice() { return dev; } } });
})();
"""


class Bridge:
    def __init__(self, gw):
        self.gw = gw
        self.lines = P.LineBuffer()
        self.txp = P.TxPages()        # dieselbe Seitenlogik wie der BLE-Server
        gw.on_tx = self._tx
        self.writes = []

    def _tx(self, data):
        self.txp.set(data)

    def write(self, arr):
        for line in self.lines.feed("web", bytes(arr)):
            self.writes.append(line)
            self.gw.handle_line("web", line)

    def read(self, uuid):
        if uuid == P.NOTIFY_UUID:
            return list(str(self.txp.n).encode())
        return list(self.txp.read("web", P.TX_UUIDS.index(uuid)))


@pytest.fixture
def server():
    handler = functools.partial(http.server.SimpleHTTPRequestHandler, directory=WEB)
    handler.log_message = lambda *a, **k: None
    httpd = http.server.ThreadingHTTPServer(("127.0.0.1", 0), handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    yield f"http://127.0.0.1:{httpd.server_address[1]}"
    httpd.shutdown()


@pytest.fixture
def browser():
    pw = sync_api.sync_playwright().start()
    b = None
    for exe in (None, os.environ.get("G1_CHROMIUM", "/opt/pw-browsers/chromium")):
        try:
            b = pw.chromium.launch(executable_path=exe) if exe else pw.chromium.launch()
            break
        except Exception as e:  # noqa: BLE001
            err = e
    if b is None:
        pw.stop()
        pytest.skip(f"Chromium nicht startbar: {err}")
    yield b
    b.close()
    pw.stop()


def test_phone_page_end_to_end(server, browser, tmp_path):
    gw = G.PhoneGateway(store_path=str(tmp_path / "d.json"))
    br = Bridge(gw)
    status = {"sim": False, "started": False, "estop": True, "ack": True, "mode": None,
              "txt": "NOT-HALT aktiv — Roboter ist weich geschaltet.", "col": "#ef5350",
              "info": "G1: Preparation (FSM 4)", "loco": {"damp": True, "preparation": False, "walk": False}}
    actions = []
    ctx = browser.new_context(viewport={"width": 412, "height": 915}, device_scale_factor=2,
                              is_mobile=True, has_touch=True)
    page = ctx.new_page()
    page.add_init_script(FAKE_BT)
    page.expose_function("pyWrite", br.write)
    page.expose_function("pyRead", br.read)
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))

    def pump(ms, until=None, publish=True):
        for _ in range(max(1, ms // 100)):
            page.wait_for_timeout(100)
            if publish:
                gw.publish_status(status)
            acts, _events = gw.tick()
            actions.extend(acts)
            if until is not None and until():
                return True
        return until() if until is not None else True

    def shot(name):
        if SHOT_DIR:
            os.makedirs(SHOT_DIR, exist_ok=True)
            page.screenshot(path=os.path.join(SHOT_DIR, name), full_page=True)

    page.goto(server + "/index.html")
    assert page.is_visible("#pairView")
    shot("1_koppeln.png")
    code = gw.start_pairing(G.ROLE_OPERATE)
    page.fill("#pairName", "Nils Pixel")
    page.fill("#pairCode", code.lower())
    page.click("#btnPair")
    assert pump(5000, lambda: gw.session is not None), errors
    assert gw.devices and list(gw.devices.values())[0]["name"] == "Nils Pixel"
    assert pump(2000, lambda: page.is_visible("#mainView"))
    assert page.inner_text("#pill") == "Live"
    assert page.is_visible("#estopBanner")
    shot("2_ansicht.png")

    # Ohne Steuerhoheit keine Bedienelemente
    assert not page.is_visible("#btnAck")
    page.click("#btnTake")
    assert pump(2000, lambda: gw.has_control())
    assert pump(1000, lambda: page.is_visible("#btnAck"))

    # Quittieren: Schieber nur halb -> nichts
    page.click("#btnAck")
    assert page.is_visible("#sheet")
    shot("3_quittieren.png")
    box = page.locator("#slider").bounding_box()
    y = box["y"] + box["height"] / 2
    page.mouse.move(box["x"] + 30, y)
    page.mouse.down()
    page.mouse.move(box["x"] + box["width"] * 0.5, y, steps=5)
    page.mouse.up()
    pump(500)
    assert [a for a in actions if a["action"] == "ack"] == []
    # ganz durch -> ack
    page.mouse.move(box["x"] + 30, y)
    page.mouse.down()
    page.mouse.move(box["x"] + box["width"] - 4, y, steps=8)
    page.mouse.up()
    assert pump(2000, lambda: any(a["action"] == "ack" for a in actions))
    assert not page.is_visible("#sheet")

    # NOT-HALT
    status.update(estop=False, ack=False, started=True, txt="Gestartet.", col="#aaa")
    page.click("#estop")
    assert pump(2000, lambda: any(a["action"] == "estop" for a in actions))

    # Alte Daten -> gesperrt (NOT-HALT bleibt)
    pump(300)
    pump(2000, publish=False)
    assert page.is_visible("#staleBar")
    assert page.inner_text("#pill") == "Daten alt"
    assert page.is_disabled("#btnModeWalk") and page.is_enabled("#estop")
    shot("4_daten_alt.png")
    pump(1000)
    assert not page.is_visible("#staleBar")

    # Seite verlassen (Bildschirm aus) -> Bedienung abgegeben
    page.evaluate("""() => {
        Object.defineProperty(document, 'visibilityState', {value: 'hidden', configurable: true});
        document.dispatchEvent(new Event('visibilitychange'));
    }""")
    assert pump(2000, lambda: not gw.has_control())
    assert errors == []
    ctx.close()


def _slide(page):
    box = page.locator("#slider").bounding_box()
    y = box["y"] + box["height"] / 2
    page.mouse.move(box["x"] + 30, y)
    page.mouse.down()
    page.mouse.move(box["x"] + box["width"] - 4, y, steps=8)
    page.mouse.up()


def test_phone_grasp_view_poses_and_controller(server, browser, tmp_path):
    gw = G.PhoneGateway(store_path=str(tmp_path / "d.json"))
    br = Bridge(gw)
    gw.set_catalog({"Demo": ["Regal_oben", "Winken"], "Allgemein": ["Ablage"]},
                   sequences=["Arbeitsplatz 1"], empty=["Neu"], moves=["Box anheben"])
    status = {"sim": False, "started": True, "estop": False, "ack": False, "mode": "grasp", "pend": None,
              "txt": "GREIFEN aktiv – Arme werden geregelt.", "col": "#fb8c00", "busy": False,
              "info": "G1: Walk (FSM 501)", "loco": {"damp": True, "preparation": True, "walk": False},
              "pad": {"n": "PS4", "t": "PS4: Hand RECHTS · Drehen · Normal", "c": "#00c83c",
                      "k": "arm", "jm": "Drehen", "sp": "Normal", "sel": "RECHTS"},
              "tmp": {"max": ["Knie L", 48, "ok"], "g": [["Bein L", 48, "ok"], ["Bein R", 46, "ok"],
                                                         ["Taille", 41, "ok"], ["Arm L", 62, "warn"],
                                                         ["Arm R", 39, "ok"]]}}
    actions = []
    ctx = browser.new_context(viewport={"width": 412, "height": 915}, device_scale_factor=2,
                              is_mobile=True, has_touch=True)
    page = ctx.new_page()
    page.add_init_script(FAKE_BT)
    page.expose_function("pyWrite", br.write)
    page.expose_function("pyRead", br.read)
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))

    def pump(ms, until=None):
        for _ in range(max(1, ms // 100)):
            page.wait_for_timeout(100)
            gw.publish_status(status)
            acts, _events = gw.tick()
            actions.extend(acts)
            if until is not None and until():
                return True
        return until() if until is not None else True

    page.goto(server + "/index.html")
    code = gw.start_pairing(G.ROLE_OPERATE)
    page.fill("#pairName", "Nils Pixel")
    page.fill("#pairCode", code)
    page.click("#btnPair")
    assert pump(4000, lambda: page.is_visible("#mainView"))
    # Controller + Temperaturen sichtbar, auch ohne Bedienung
    assert page.inner_text("#tileArt b") == "Drehen"
    assert page.inner_text("#tileSpeed b") == "Normal" and page.inner_text("#tileHand b") == "RECHTS"
    assert page.locator("#tmpBox .tile").count() == 6
    page.click("#btnTake")
    assert pump(2000, lambda: gw.has_control() and page.is_visible("#secGrasp"))
    assert pump(2000, lambda: page.locator("#seqs button").count() == 1)   # Katalog angekommen
    assert page.inner_text("#btnTake") == "Abgeben"
    if SHOT_DIR:
        os.makedirs(SHOT_DIR, exist_ok=True)
        page.screenshot(path=os.path.join(SHOT_DIR, "5_greifen.png"))
    # Alles bis »Abläufe« ohne Scrollen sichtbar (Bildschirm 915 px minus NOT-HALT)
    bottom = page.evaluate("document.getElementById('seqs').getBoundingClientRect().bottom")
    assert bottom < 915 - 100, bottom

    # Pose anfahren: Liste -> Pose -> Schieber
    page.click("#btnPoseGo")
    assert page.is_visible("#poseSheet")
    if SHOT_DIR:
        page.screenshot(path=os.path.join(SHOT_DIR, "6_pose_liste.png"))
    page.click("#poseList button:has-text('Regal oben')")
    assert page.is_visible("#sheet")
    _slide(page)
    assert pump(2000, lambda: any(a["action"] == "pose" and a["arg"] == "Regal_oben" for a in actions))

    # Relative Bewegung aus derselben Liste
    page.click("#btnPoseGo")
    page.click("#poseList button:has-text('Box anheben')")
    _slide(page)
    assert pump(2000, lambda: any(a["action"] == "move" and a["arg"] == "Box anheben" for a in actions))

    # Pose speichern: Formular
    page.click("#btnPoseSave")
    assert page.is_visible("#saveSheet") and page.is_disabled("#saveOk")
    page.fill("#saveName", "Winken")
    assert "überschrieben" in page.inner_text("#saveWarn")
    page.fill("#saveName", "Tisch links")
    page.uncheck("#cRA")
    page.uncheck("#cRH")
    page.select_option("#saveCat", "Allgemein")
    assert page.locator("#saveSeq option").all_inner_texts() == ["— nicht anhängen —", "Arbeitsplatz 1", "Neu"]
    page.select_option("#saveSeq", "Neu")
    if SHOT_DIR:
        page.screenshot(path=os.path.join(SHOT_DIR, "7_pose_speichern.png"))
    page.click("#saveOk")
    assert pump(2000, lambda: any(a["action"] == "pose_save" for a in actions))
    save = [a for a in actions if a["action"] == "pose_save"][-1]
    assert save["arg"] == "1010|Allgemein|Neu|Tisch links"
    assert errors == []
    ctx.close()


def test_phone_sequence_step_mode_next(server, browser, tmp_path):
    """Ablauf »Schritt für Schritt«: »Weiter« erscheint nur beim Warten und
    schickt seq_next; Modus-Knoepfe schicken seq_mode."""
    gw = G.PhoneGateway(store_path=str(tmp_path / "d.json"))
    br = Bridge(gw)
    gw.set_catalog({"Demo": ["A", "B"]}, sequences=["Kiste", "Tisch"])
    status = {"sim": True, "started": True, "estop": False, "ack": False, "mode": "grasp",
              "pend": None, "txt": "Kiste · Schritt 1/3: A …", "col": "#fb8c00", "busy": True,
              "sm": "step", "seq": {"s": "moving", "n": "Kiste", "i": 1, "t": 3}}
    actions = []
    ctx = browser.new_context(viewport={"width": 412, "height": 915}, device_scale_factor=2,
                              is_mobile=True, has_touch=True)
    page = ctx.new_page()
    page.add_init_script(FAKE_BT)
    page.expose_function("pyWrite", br.write)
    page.expose_function("pyRead", br.read)
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))

    def pump(ms, until=None):
        for _ in range(max(1, ms // 100)):
            page.wait_for_timeout(100)
            gw.publish_status(status)
            acts, _events = gw.tick()
            actions.extend(acts)
            for a in acts:
                gw.result(a["id"], True, "ok")
            if until is not None and until():
                return True
        return until() if until is not None else True

    page.goto(server + "/index.html")
    code = gw.start_pairing(G.ROLE_OPERATE)
    page.fill("#pairName", "Nils Pixel")
    page.fill("#pairCode", code)
    page.click("#btnPair")
    assert pump(4000, lambda: page.is_visible("#mainView"))
    page.click("#btnTake")
    assert pump(2000, lambda: gw.has_control() and page.is_visible("#secGrasp"))
    assert pump(2000, lambda: page.locator("#seqs button").count() == 2)   # Liste "s"
    assert "on" in page.get_attribute("#btnSeqStep", "class")
    assert not page.is_visible("#btnSeqNext")                              # faehrt noch
    status["seq"] = {"s": "waiting", "n": "Kiste", "i": 1, "t": 3}
    status["txt"] = "Kiste · Schritt 1/3: erreicht. Weiter mit »Weiter« oder L3"
    assert pump(1500, lambda: page.is_visible("#btnSeqNext"))
    assert "2/3" in page.inner_text("#btnSeqNext")
    if SHOT_DIR:
        os.makedirs(SHOT_DIR, exist_ok=True)
        page.screenshot(path=os.path.join(SHOT_DIR, "8_ablauf_weiter.png"))
    page.click("#btnSeqNext")
    assert pump(2000, lambda: any(a["action"] == "seq_next" for a in actions))
    page.click("#btnSeqAuto")
    assert pump(2000, lambda: any(a["action"] == "seq_mode" and a["arg"] == "auto"
                                  for a in actions))
    assert errors == []
    ctx.close()


def test_phone_messmodus_zeiten(server, browser, tmp_path):
    """Messmodus (?mess): Handy-Zeitstempel + PC-Empfangszeiten -> Auswertung V8 Handy."""
    import sys
    import time
    from g1pilot.teleoperation.phone.timing_log import TimingLog
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools", "eval"))
    import eval_common as ec
    import v8_handy_auswerten as vh

    gw = G.PhoneGateway(store_path=str(tmp_path / "d.json"))
    gw.timing = TimingLog(root=str(tmp_path / "eval"))
    br = Bridge(gw)

    def write(arr):                      # wie BleServer.write: Empfangszeit beim Eintreffen
        t_rx = (time.time() * 1000.0, time.monotonic() * 1000.0)
        for line in br.lines.feed("web", bytes(arr)):
            gw.handle_line("web", line, t_rx=t_rx)
    status = {"sim": False, "started": True, "estop": False, "ack": False, "mode": "grasp",
              "txt": "Gestartet.", "col": "#aaa", "info": "", "loco": {}}
    actions = []
    ctx = browser.new_context(viewport={"width": 412, "height": 915}, is_mobile=True, has_touch=True)
    page = ctx.new_page()
    page.add_init_script(FAKE_BT)
    page.expose_function("pyWrite", write)
    page.expose_function("pyRead", br.read)
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))

    def pump(ms, until=None):
        for _ in range(max(1, ms // 100)):
            page.wait_for_timeout(100)
            gw.publish_status(status)
            acts, _ev = gw.tick()
            for a in acts:               # wie link._do_estop: Ausfuehrung + Senden protokollieren
                if a["action"] == "estop" and a.get("t_rx"):
                    t = time.monotonic() * 1000.0
                    gw.timing.row(art="estop", aktion="estop", id=a["id"], rx_wall_ms=a["t_rx"][0],
                                  rx_mono_ms=a["t_rx"][1], exec_mono_ms=t, pub_mono_ms=t + 0.2)
                    gw.result(a["id"], True, "NOT-HALT ausgelöst.")
            actions.extend(acts)
            if until is not None and until():
                return True
        return until() if until is not None else True

    page.goto(server + "/index.html?mess")
    code = gw.start_pairing(G.ROLE_OPERATE)
    page.fill("#pairName", "Mess")
    page.fill("#pairCode", code)
    page.click("#btnPair")
    assert pump(5000, lambda: gw.session is not None), errors
    assert pump(2000, lambda: page.is_visible("#mainView"))
    for _ in range(3):
        page.click("#estop")
        assert pump(2000, lambda: page.inner_text("#messInfo").count("Klick→Antwort") >= 1
                    and "– ms\n" not in page.inner_text("#messInfo") + "\n")
        pump(600)
    assert len([a for a in actions if a["action"] == "estop"]) == 3
    assert "Messmodus" in page.inner_text("#messInfo")
    assert errors == []
    ctx.close()

    out = tmp_path / "aus"
    assert vh.main([gw.timing.path, "--out", str(out)]) == 0
    d = os.path.join(out, "v8_handy_auswertung", os.listdir(out / "v8_handy_auswertung")[0])
    _m, _c, rows = ec.read_csv(os.path.join(d, "druecke.csv"))
    assert len(rows) == 3
    for r in rows:
        assert float(r["handy_warten_ms"]) >= 0.0
        assert 0.0 <= float(r["ble_schreiben_ms"]) < 1000.0
        # gleiche Uhr im Test: Versatz ~ 0, Hinweg zwischen 0 und Schreibdauer
        assert -1.0 <= float(r["ble_hin_ms"]) <= float(r["ble_schreiben_ms"]) + 1.0
        assert float(r["pc_warten_ms"]) >= 0.0
        assert r["klick_bis_topic_ms"] != ""


def test_phone_estop_vorrang(server, browser, tmp_path):
    """NOT-HALT drängelt sich in der Bluetooth-Warteschlange vor (Handy-Seite v13).

    Jeder Lesevorgang dauert hier 120 ms, und die Seite liest den Status fast
    ununterbrochen (Herzschlag, Abfrage, Benachrichtigungen). Ohne Vorrang wartete der
    NOT-HALT hinter allen schon eingereihten Vorgängen (am echten G1 280–660 ms).
    Mit Vorrang wartet er höchstens den einen laufenden Vorgang ab."""
    import re
    import time

    gw = G.PhoneGateway(store_path=str(tmp_path / "d.json"))
    br = Bridge(gw)
    slow = {"on": False}

    def read(uuid):
        if slow["on"]:
            time.sleep(0.12)
        return br.read(uuid)

    status = {"sim": False, "started": True, "estop": False, "ack": False, "mode": "grasp",
              "txt": "Gestartet. " + "x" * 600, "col": "#aaa", "info": "", "loco": {}}
    actions = []
    ctx = browser.new_context(viewport={"width": 412, "height": 915}, is_mobile=True, has_touch=True)
    page = ctx.new_page()
    page.add_init_script(FAKE_BT)
    page.expose_function("pyWrite", lambda arr: [gw.handle_line("web", line) for line in
                                                 br.lines.feed("web", bytes(arr))])
    page.expose_function("pyRead", read)
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))

    def pump(ms, until=None):
        for _ in range(max(1, ms // 100)):
            page.wait_for_timeout(100)
            gw.publish_status(status)
            acts, _ev = gw.tick()
            for a in acts:
                if a["action"] == "estop":
                    gw.result(a["id"], True, "NOT-HALT ausgelöst.")
            actions.extend(acts)
            if until is not None and until():
                return True
        return until() if until is not None else True

    page.goto(server + "/index.html?mess")
    code = gw.start_pairing(G.ROLE_OPERATE)
    page.fill("#pairName", "Vorrang")
    page.fill("#pairCode", code)
    page.click("#btnPair")
    assert pump(5000, lambda: gw.session is not None), errors
    assert pump(2000, lambda: page.is_visible("#mainView"))
    slow["on"] = True
    werte = []
    for k in range(3):
        for _ in range(4):                       # Warteschlange mit Lesevorgängen füllen
            page.evaluate("window.dispatchEvent(new Event('focus'))")
        pump(300)
        page.click("#estop")
        assert pump(4000, lambda: page.inner_text("#messInfo").count("Klick→Senden") >= k + 1
                    and "Klick→Senden – ms" not in page.inner_text("#messInfo"))
        txt = page.inner_text("#messInfo")
        werte = [float(x) for x in re.findall(r"Klick→Senden ([0-9.]+) ms", txt)]
        pump(400)
    assert len(werte) == 3, werte
    # höchstens ein laufender Lesevorgang (120 ms) plus Spielraum für den Browser
    assert max(werte) < 300, werte
    assert errors == []
    ctx.close()
