// G1 Handy: Bedienung der Demo-GUI ueber Bluetooth LE (Web Bluetooth, Chrome/Android).
// Sicherheit: siehe docs/12-A-Handy.md. Kurz:
//  * Geraete-Schluessel aus dem Kopplungscode (nie gesendet), jede Nachricht
//    signiert + Zaehler; der PC prueft Rolle, Steuerhoheit und Statusbezug.
//  * Herzschlag 5 Hz nur bei sichtbarer Seite; Seite weg -> Bedienung abgeben.
//  * Anzeige aelter als 1,5 s -> alles gesperrt ausser NOT-HALT und Pose speichern.
import * as P from "./proto.js";

const $ = (id) => document.getElementById(id);
const STORE = "g1phone.v1";
const HB_MS = 200;
const FRESH_MS = 1500;
const SESSION_LOST_MS = 3000;

let cfg = loadCfg();          // {dev, key(hex), name}
let device = null, chars = null;
let sess = null;              // {skey, c, cin}
let body = null, lastQ = -1, lastAt = 0, lastSigAt = 0;
let preWaiters = [];
let seen = new Set();
let opDepth = 0;
let reading = false, readAgain = false;
let wakeLock = null;
let loggingIn = false;

// ── Messmodus (?mess): Zeitstempel fuer die Not-Halt-Messung (V8 Handy) ──
// Seite mit ".../G1/?mess" oeffnen. Jede Nachricht traegt dann m = {n, ts, prev, res}:
// ts = Sendebeginn (Handy-Uhr, ms), prev = [n, ts, te, tw] der vorigen Nachricht
// (te = signiert, tw = Schreiben bestaetigt), res = [[id, t_antwort], ...].
// Der PC schreibt dazu seine Empfangszeiten mit (data/eval/v8_handy/).
// Aus den Paaren (ts, tw) <-> PC-Empfang laesst sich der Uhrversatz eingrenzen.
const MESS = new URLSearchParams(location.search).has("mess");
const nowMs = () => performance.timeOrigin + performance.now();
let mN = 0, mPrev = null, mRes = [];
const mEstop = new Map();      // id -> {tc, ts, tw, tr}

function loadCfg() {
  try { return JSON.parse(localStorage.getItem(STORE)) || null; } catch (e) { return null; }
}
function saveCfg(c) {
  cfg = c;
  try { c ? localStorage.setItem(STORE, JSON.stringify(c)) : localStorage.removeItem(STORE); } catch (e) { /* privat */ }
}

// ── GATT-Zugriffe nacheinander (Web Bluetooth kann nur einen gleichzeitig) ──
// Eine Warteschlange fuer alle Vorgaenge. NOT-HALT (prio) stellt sich VORNE an und
// laesst ein laufendes Statuslesen nach der aktuellen Seite abbrechen (urgent()).
// Einen GATT-Vorgang, der schon laeuft, kann der Browser nicht unterbrechen: der
// NOT-HALT wartet hoechstens noch diesen einen Vorgang ab.
const opList = [];
let opBusy = false, opPrio = 0;
const urgent = () => opPrio > 0;
function enqueue(fn, prio = false) {
  opDepth++;
  if (prio) opPrio++;
  return new Promise((resolve, reject) => {
    const job = { fn, prio, resolve, reject };
    if (prio) {
      let k = 0;
      while (k < opList.length && opList[k].prio) k++;   // hinter fruehere NOT-HALTs
      opList.splice(k, 0, job);
    } else {
      opList.push(job);
    }
    opRun();
  });
}
async function opRun() {
  if (opBusy) return;
  opBusy = true;
  while (opList.length) {
    const job = opList.shift();
    try { job.resolve(await job.fn()); } catch (e) { job.reject(e); }
    opDepth--;
    if (job.prio) opPrio--;
  }
  opBusy = false;
}
const writeRaw = (text) => enqueue(() => chars.rx.writeValueWithResponse(P.line(text)));

function sendSigned(obj, prio = false) {
  if (!sess) return Promise.reject(new Error("keine Sitzung"));
  const s = sess;
  return enqueue(async () => {
    s.c += 1;
    let rec = null;
    if (MESS) {
      rec = { n: ++mN, ts: nowMs() };
      obj.m = Object.assign({}, obj.m || {}, { n: rec.n, ts: rec.ts, prev: mPrev, res: mRes.splice(0) });
    }
    const l = await P.encodeSigned(s.skey, "c2s", s.c, obj);
    if (rec) rec.te = nowMs();
    await chars.rx.writeValueWithResponse(P.line(l));
    if (rec) {
      rec.tw = nowMs();
      mPrev = [rec.n, rec.ts, rec.te, rec.tw];
      const e = obj.i && mEstop.get(obj.i);
      if (e) { e.ts = rec.ts; e.tw = rec.tw; messShow(); }
    }
  }, prio);
}

async function readTx() {
  return enqueue(async () => {
    const page = async (i) => {
      const dv = await chars.tx[i].readValue();
      return P.parsePage(new Uint8Array(dv.buffer, dv.byteOffset, dv.byteLength));
    };
    for (let attempt = 0; attempt < 3; attempt++) {
      if (urgent()) return null;            // NOT-HALT wartet: Statuslesen abbrechen
      const p0 = await page(0);
      const pages = [p0];
      for (let i = 1; i < p0.k; i++) {
        if (urgent()) return null;          // nach der aktuellen Seite abbrechen
        pages.push(await page(i));
      }
      const j = P.joinPages(pages);
      if (j) return j;
    }
    return null;
  });
}

function scheduleRead() {
  if (!chars) return;
  if (reading) { readAgain = true; return; }
  reading = true;
  readTx().then(onTx).catch(() => {}).finally(() => {
    reading = false;
    if (readAgain) { readAgain = false; scheduleRead(); }
  });
}

async function onTx(j) {
  if (!j) return;
  let doc;
  try { doc = JSON.parse(j.text); } catch (e) { return; }
  if (doc.pre && cfgDev() && doc.pre.to === cfgDev()) {
    preWaiters.slice().forEach((w) => w(doc.pre));
  }
  if (doc.a && sess) {
    const got = await P.checkSigned(sess.skey, "s2c", doc.a);
    if (got && got.c > sess.cin) {
      sess.cin = got.c;
      lastSigAt = Date.now();
      onBody(got.obj);
    }
  }
}

let pairingDev = null;
const cfgDev = () => (cfg && cfg.dev) || pairingDev;

// Antwort vor der Anmeldung: nur die zu UNSERER Anfrage (re = unsere Nonce).
function waitPre(types, ms, re) {
  return new Promise((resolve, reject) => {
    const poll = setInterval(scheduleRead, 150);
    const done = (fn, v) => { clearInterval(poll); clearTimeout(t); preWaiters = preWaiters.filter((x) => x !== w); fn(v); };
    const w = (pre) => { if (pre.re === re && types.includes(pre.t)) done(resolve, pre); };
    const t = setTimeout(() => done(reject, new Error("Keine Antwort vom PC.")), ms);
    preWaiters.push(w);
  });
}

// ── Verbinden / Koppeln / Anmelden ───────────────────────────────────────
async function connect() {
  if (!navigator.bluetooth) throw new Error("Kein Web Bluetooth.");
  device = await navigator.bluetooth.requestDevice({ filters: [{ services: [P.SERVICE_UUID] }] });
  device.addEventListener("gattserverdisconnected", onDisconnected);
  setPill("Verbinde …", "busy");
  const server = await device.gatt.connect();
  const svc = await server.getPrimaryService(P.SERVICE_UUID);
  const rx = await svc.getCharacteristic(P.RX_UUID);
  const notify = await svc.getCharacteristic(P.NOTIFY_UUID);
  const tx = [];
  for (const u of P.TX_UUIDS) tx.push(await svc.getCharacteristic(u));
  chars = { rx, notify, tx };
  await notify.startNotifications();
  notify.addEventListener("characteristicvaluechanged", scheduleRead);
  scheduleRead();
}

async function pair(name, code) {
  if (P.normalizeCode(code).length !== P.CODE_LEN) throw new Error("Der Code hat 16 Zeichen.");
  if (!chars) await connect();
  const dev = P.nonce() + P.nonce();
  const np = P.nonce();
  pairingDev = dev;
  const wait = waitPre(["paired", "pair_fail"], 5000, np);
  await writeRaw(JSON.stringify({ t: "pair", dev, name, np, mac: await P.pairMac(code, dev, name, np) }));
  const pre = await wait;
  if (pre.t !== "paired") throw new Error(pre.m || "Kopplung abgelehnt.");
  if (pre.mac !== await P.pairedMac(code, dev, np)) throw new Error("Antwort nicht vom PC mit diesem Code.");
  const key = await P.deviceKey(code, dev, np);
  saveCfg({ dev, key: P.hex(key), name, role: pre.role });
  pairingDev = null;
}

async function login() {
  if (loggingIn || !chars || !cfg) return;
  loggingIn = true;
  try {
    sess = null;
    const dk = P.unhex(cfg.key);
    const nc = P.nonce();
    const wait = waitPre(["chal", "unknown", "busy", "auth_fail"], 4000, nc);
    await writeRaw(JSON.stringify({ t: "hello", dev: cfg.dev, nc }));
    const pre = await wait;
    if (pre.t === "unknown") { saveCfg(null); throw new Error(pre.m || "Nicht mehr gekoppelt."); }
    if (pre.t !== "chal") throw new Error(pre.m || "Anmeldung abgelehnt.");
    if (pre.srv !== await P.serverProof(dk, cfg.dev, nc, pre.ns)) throw new Error("Gegenstelle ist nicht dein PC.");
    const skey = await P.sessionKey(dk, nc, pre.ns);
    sess = { skey, c: 0, cin: 0 };
    lastSigAt = Date.now();
    await writeRaw(JSON.stringify({ t: "auth", dev: cfg.dev, cli: await P.clientProof(dk, cfg.dev, nc, pre.ns) }));
    scheduleRead();
    requestWakeLock();
  } finally {
    loggingIn = false;
    render();
  }
}

function onDisconnected() {
  chars = null; sess = null; body = null; lastQ = -1;
  releaseWakeLock();
  setPill("Getrennt", "");
  render();
}

async function disconnect() {
  try { if (sess) await sendSigned({ t: "bye" }); } catch (e) { /* egal */ }
  if (device && device.gatt.connected) device.gatt.disconnect();
  onDisconnected();
}

// ── Status / Ergebnisse ──────────────────────────────────────────────────
// Posenliste kommt nur auf Anfrage ({t:"cat"}); jeder Status traegt ihren Hash "ph".
let catalog = { g: {}, cut: false, h: null }, catAskedAt = 0;
function onBody(b) {
  if (typeof b.q === "number" && b.q > lastQ) { lastQ = b.q; lastAt = Date.now(); }
  body = b;
  if (b.cat && b.cat.h) catalog = b.cat;
  if (b.ph && b.ph !== catalog.h && Date.now() - catAskedAt > 1500) {
    catAskedAt = Date.now();
    sendSigned({ t: "cat" }).catch(() => {});
  }
  for (const r of b.r || []) {
    if (r.i && !seen.has(r.i) && mine.has(r.i)) {
      seen.add(r.i); toast(r.m, !r.ok);
      if (MESS) {
        const t = nowMs();
        mRes.push([r.i, t]);
        const e = mEstop.get(r.i);
        if (e) { e.tr = t; messShow(); }
      }
    }
  }
  render();
}

const mine = new Set();
function cmd(a, x, tc) {
  if (!sess || (!body && a !== "estop")) return;
  const i = P.nonce();
  mine.add(i);
  const o = { t: "cmd", a, x: x ?? null, s: lastQ, i };
  if (MESS && a === "estop") {
    mEstop.set(i, { tc });
    o.m = { tc };
  }
  sendSigned(o, a === "estop").catch((e) => toast("Nicht gesendet: " + e.message, true));
  if (a === "estop") setTimeout(scheduleRead, 0);   // Status danach frisch holen
}

// ── Herzschlag + Wachhund ────────────────────────────────────────────────
setInterval(() => {
  if (!sess || document.visibilityState !== "visible") return;
  if (opDepth < 3) sendSigned({ t: "hb" }).catch(() => {});
  if (Date.now() - lastSigAt > SESSION_LOST_MS && chars && !loggingIn) {
    login().catch((e) => toast(e.message, true));      // Sitzung weg -> neu anmelden
  }
}, HB_MS);
setInterval(() => { if (chars) scheduleRead(); }, 400);   // falls Notifys ausbleiben
setInterval(render, 250);

document.addEventListener("visibilitychange", () => {
  if (document.visibilityState !== "visible") {
    // Tasche/Sperrbildschirm/App-Wechsel: Bedienung sofort abgeben.
    if (sess && body && body.me && body.me.ctl) sendSigned({ t: "cmd", a: "release", s: lastQ, i: P.nonce() }).catch(() => {});
    releaseWakeLock();
  } else if (chars && cfg) {
    requestWakeLock();
    if (Date.now() - lastSigAt > SESSION_LOST_MS) login().catch((e) => toast(e.message, true));
  }
});

async function requestWakeLock() {
  try { if ("wakeLock" in navigator && !wakeLock) wakeLock = await navigator.wakeLock.request("screen"); } catch (e) { /* egal */ }
}
function releaseWakeLock() {
  try { if (wakeLock) wakeLock.release(); } catch (e) { /* egal */ }
  wakeLock = null;
}

// ── Oberflaeche ──────────────────────────────────────────────────────────
// Strich-Icons (Lucide, ISC, wie resource/icons/ui) statt Emojis.
const ICONS = {
  "play": '<polygon points="6 3 20 12 6 21 6 3"/>',
  "chevron-right": '<path d="m9 18 6-6-6-6"/>',
  "arrow-up-down": '<path d="m21 16-4 4-4-4"/><path d="M17 20V4"/><path d="m3 8 4-4 4 4"/><path d="M7 4v16"/>',
  "square": '<rect width="18" height="18" x="3" y="3" rx="2"/>',
};
function svgIcon(name, after) {
  const s = document.createElementNS("http://www.w3.org/2000/svg", "svg");
  s.setAttribute("viewBox", "0 0 24 24");
  s.setAttribute("class", after ? "ic after" : "ic");
  s.setAttribute("aria-hidden", "true");
  s.innerHTML = ICONS[name] || "";
  return s;
}
// Text mit Icon davor (after = Icon dahinter, z. B. »Weiter >«).
function setIconText(el, name, text, after) {
  el.textContent = "";
  if (!after) el.appendChild(svgIcon(name));
  el.appendChild(document.createTextNode(text));
  if (after) el.appendChild(svgIcon(name, true));
}
function setPill(text, cls) { const p = $("pill"); p.textContent = text; p.className = "pill " + (cls || ""); }
const show = (id, on) => $(id).classList.toggle("hidden", !on);

let toastT = null;
function toast(text, bad) {
  const t = $("toast");
  t.textContent = text; t.className = bad ? "bad" : "";
  clearTimeout(toastT);
  toastT = setTimeout(() => t.classList.add("hidden"), 3500);
}

function fresh() { return body && Date.now() - lastAt < FRESH_MS; }

function render() {
  show("unsupported", !navigator.bluetooth);
  const connected = !!chars;
  show("pairView", !cfg);
  show("connectView", !!cfg && !sess);
  show("mainView", !!sess && !!body);
  if (cfg) $("connectInfo").textContent = `Gekoppelt als »${cfg.name}«` + (cfg.role === "view" ? " (nur Ansicht)" : "") + ".";
  $("btnConnect").disabled = loggingIn;
  $("btnConnect").textContent = connected ? "Anmelden" : "Mit G1 verbinden";
  $("estop").disabled = !sess;

  if (!connected) { setPill("Getrennt", ""); return; }
  if (!sess || !body) { setPill(loggingIn ? "Anmelden …" : "Verbunden", "busy"); return; }
  const ok = fresh();
  setPill(ok ? "Live" : "Daten alt", ok ? "ok" : "stale");
  const st = body.st || {}, me = body.me || {};
  show("staleBar", !ok);
  show("estopBanner", !!st.estop);
  const t = $("stText");
  t.textContent = st.txt || "—";
  t.style.borderLeftColor = st.col || "#555";
  $("stInfo").textContent = [st.sim ? "SIM" : "REAL", st.info, st.seq && st.seq.s === "waiting" ? "Ablauf wartet" : st.busy ? "Bewegung läuft" : ""].filter(Boolean).join(" · ");
  renderPad(st.pad);
  renderTemps(st.tmp);

  const operator = me.role === "operate";
  const ctl = !!me.ctl;
  $("meInfo").textContent = !operator ? "Dieses Handy darf nur ansehen (und NOT-HALT)."
    : ctl ? "" : "Nur Ansicht. Zum Bedienen oben »Bedienen« tippen.";
  show("meInfo", !operator || !ctl);
  show("btnTake", operator);
  $("btnTake").textContent = ctl ? "Abgeben" : "Bedienen";
  $("btnTake").classList.toggle("on", ctl);
  $("btnTake").disabled = !ok && !ctl;
  show("btnStopMove", operator && !!st.busy);
  const seq = st.seq || null;
  const waiting = !!seq && seq.s === "waiting";
  show("btnSeqNext", operator && waiting);
  if (waiting) setIconText($("btnSeqNext"), "chevron-right", `Weiter  (${seq.i + 1}/${seq.t}${seq.n ? " · " + seq.n : ""})`, true);

  const can = operator && ctl && ok;
  show("controls", operator && ctl);
  show("btnAck", !!st.ack);
  $("btnAck").textContent = st.estop ? "NOT-HALT quittieren …" : "Start …";
  show("secLoco", !st.sim);
  const loco = st.loco || {};
  $("btnDamp").disabled = !can || !loco.damp;
  $("btnPrep").disabled = !can || !loco.preparation;
  $("btnWalkFsm").disabled = !can || !loco.walk;
  const started = !!st.started && !st.ack;
  $("btnModeWalk").disabled = !can || !started || st.mode === "walk" || st.pend === "walk";
  $("btnModeGrasp").disabled = !can || !started || st.mode === "grasp";
  $("btnModeWalk").classList.toggle("on", st.mode === "walk");
  $("btnModeGrasp").classList.toggle("on", st.mode === "grasp");
  $("btnAck").disabled = !can;
  const grasp = st.mode === "grasp" && !st.pend;
  show("secGrasp", grasp);
  for (const id of ["btnHandsOpen", "btnHandsClose", "btnLeftClose", "btnRightClose", "btnSafe", "btnHome",
    "btnPoseGo"]) $(id).disabled = !can;
  $("btnPoseSave").disabled = !(operator && ctl);     // Speichern bewegt nichts: auch bei »Daten alt«
  renderSeqs(sequences(), can);
  $("btnSeqNext").disabled = !can;
  for (const [id, m] of [["btnSeqAuto", "auto"], ["btnSeqStep", "step"]]) {
    $(id).classList.toggle("on", st.sm === m);
    $(id).disabled = !can;
  }
}

// Controller: Art (Verschieben/Drehen/Gehen/Hüfte), Tempo, Hand -- was am Pad nur die LED zeigt.
const PAD_ART = { walking: "Geht", walkmode: "Gehen", waist: "Hüfte", estop: "NOT-HALT", off: "–" };
function renderPad(pad) {
  show("padBox", !!pad);
  if (!pad) return;
  const tile = (id, title, val, color) => {
    const el = $(id);
    el.querySelector("small").textContent = title;
    el.querySelector("b").textContent = val || "–";
    el.style.borderTopColor = color || "#444";
  };
  const art = pad.k === "arm" ? pad.jm : PAD_ART[pad.k] || "–";
  tile("tileArt", pad.n || "Controller", art, pad.c);
  tile("tileSpeed", pad.k === "walking" || pad.k === "walkmode" ? "Geh-Tempo" : "Tempo", pad.sp, pad.c);
  tile("tileHand", "Hand", pad.k === "arm" ? pad.sel : "–", pad.c);
  const line = pad.k === "off" || pad.k === "estop" || pad.k === "walking";
  show("padLine", line);
  $("padLine").textContent = line ? pad.t : "";
}

// Temperaturen (echter G1): Max + Gruppen, Farbe wie in der PC-GUI.
const TEMP_COLOR = { ok: "#2e7d32", warn: "#f9a825", crit: "#c62828", none: "#424242" };
let tmpKey = "";
function renderTemps(tmp) {
  show("tmpBox", !!tmp);
  if (!tmp) return;
  const key = JSON.stringify(tmp);
  if (key === tmpKey) return;
  tmpKey = key;
  const box = $("tmpBox");
  box.innerHTML = "";
  const add = (title, val, lvl, tip) => {
    const d = document.createElement("div");
    d.className = "tile";
    d.style.background = TEMP_COLOR[lvl] || TEMP_COLOR.none;
    d.title = tip || "";
    d.innerHTML = "<small></small><b></b>";
    d.querySelector("small").textContent = title;
    d.querySelector("b").textContent = val;
    box.appendChild(d);
  };
  if (tmp.old || !tmp.max) { add("Temp.", "–", "none", "Keine Temperaturdaten"); return; }
  add("Max °C", String(tmp.max[1]), tmp.max[2], tmp.max[0]);
  for (const [title, val, lvl] of tmp.g || []) add(title, String(val), lvl);
}

// Ablaeufe: Liste "s" des Katalogs (pose_store); aeltere PC-GUI: Kategorien »Ablauf …«.
function sequences() {
  if (Array.isArray(catalog.s)) return catalog.s.slice().sort((a, b) => a.localeCompare(b));
  return Object.entries(catalog.g || {})
    .filter(([cat, names]) => cat.startsWith("Ablauf ") && names.length)
    .map(([cat]) => cat.slice("Ablauf ".length).trim())
    .sort((a, b) => a.localeCompare(b));
}

let seqKey = "";
function renderSeqs(seqs, can) {
  const box = $("seqs");
  show("seqCap", seqs.length > 0);
  show("seqModeRow", seqs.length > 0);
  const key = JSON.stringify(seqs);
  if (key !== seqKey) {
    seqKey = key;
    box.innerHTML = "";
    for (const name of seqs) {
      const b = document.createElement("button");
      setIconText(b, "play", `${name} …`);
      b.addEventListener("click", () => confirmAction(`Ablauf »${name}«`,
        "Die Arme bewegen sich. Bricht die Verbindung ab, wird der Ablauf gestoppt.", () => cmd("seq", name)));
      box.appendChild(b);
    }
  }
  for (const b of box.querySelectorAll("button")) b.disabled = !can;
}

// ── Posen: anfahren (Liste) und speichern (Formular) ─────────────────────
const prettyPose = (n) => n.replace(/_/g, " ");
function openPoseList() {
  const list = $("poseList");
  list.innerHTML = "";
  const groups = Object.entries(catalog.g || {}).filter(([, names]) => names.length);
  if (!groups.length) list.textContent = "Noch keine Pose gespeichert (oder Liste lädt noch).";
  for (const [cat, names] of groups) {
    const h = document.createElement("div");
    h.className = "cat";
    h.textContent = cat;
    list.appendChild(h);
    for (const name of names) {
      const b = document.createElement("button");
      b.textContent = prettyPose(name);
      b.addEventListener("click", () => {
        show("poseSheet", false);
        confirmAction(`Pose »${prettyPose(name)}«`,
          "Die Arme fahren geplant in diese Pose. Bricht die Verbindung ab, wird gestoppt.", () => cmd("pose", name));
      });
      list.appendChild(b);
    }
  }
  const moves = catalog.m || [];
  if (moves.length) {
    const h = document.createElement("div");
    h.className = "cat";
    setIconText(h, "arrow-up-down", "Relative Bewegungen");
    list.appendChild(h);
    for (const name of moves) {
      const b = document.createElement("button");
      setIconText(b, "arrow-up-down", name);
      b.addEventListener("click", () => {
        show("poseSheet", false);
        confirmAction(`Bewegung »${name}«`,
          "Die Hände bewegen sich relativ zur aktuellen Stellung. Bricht die Verbindung ab, wird gestoppt.",
          () => cmd("move", name));
      });
      list.appendChild(b);
    }
  }
  show("poseCut", !!catalog.cut);
  show("poseSheet", true);
}
$("btnPoseGo").addEventListener("click", openPoseList);
$("poseCancel").addEventListener("click", () => show("poseSheet", false));

function openSave() {
  const sel = $("saveCat");
  const cats = Object.keys(catalog.g || {});
  if (!cats.includes("Demo")) cats.unshift("Demo");
  const keep = sel.value || "Demo";
  sel.innerHTML = "";
  for (const c of cats) {
    const o = document.createElement("option");
    o.value = o.textContent = c;
    sel.appendChild(o);
  }
  sel.value = cats.includes(keep) ? keep : "Demo";
  // Ablauf zum Anhaengen: startbare ("s") und noch leere ("e") Ablaeufe.
  const seqSel = $("saveSeq");
  seqSel.innerHTML = "";
  const names = [...new Set([...(catalog.s || []), ...(catalog.e || [])])].sort((a, b) => a.localeCompare(b));
  for (const [v, label] of [["", "— nicht anhängen —"], ...names.map((n) => [n, n])]) {
    const o = document.createElement("option");
    o.value = v;
    o.textContent = label;
    seqSel.appendChild(o);
  }
  $("saveName").value = "";
  checkSave();
  show("saveSheet", true);
}
function saveMask() { return ["cLA", "cRA", "cLH", "cRH"].map((id) => ($(id).checked ? "1" : "0")).join(""); }
function checkSave() {
  const name = $("saveName").value.trim();
  const exists = Object.values(catalog.g || {}).some((ns) => ns.includes(name));
  const msg = !name ? "" : saveMask() === "0000" ? "Mindestens Arm oder Hand wählen."
    : exists ? `»${name}« gibt es schon und wird überschrieben.` : "";
  $("saveWarn").textContent = msg;
  show("saveWarn", !!msg);
  $("saveOk").disabled = !name || saveMask() === "0000";
}
for (const id of ["saveName", "cLA", "cRA", "cLH", "cRH"]) $(id).addEventListener("input", checkSave);
$("btnPoseSave").addEventListener("click", openSave);
$("saveCancel").addEventListener("click", () => show("saveSheet", false));
$("saveOk").addEventListener("click", () => {
  const name = $("saveName").value.trim().replace(/\|/g, "/");
  // Speichern bewegt nichts: nur Bedienung noetig, keine frische Anzeige.
  if (!name || !(body && body.me && body.me.ctl)) { toast("Erst »Bedienen« – nichts gespeichert.", true); return; }
  const clean = (v) => v.replace(/\|/g, "/");
  cmd("pose_save", `${saveMask()}|${clean($("saveCat").value)}|${clean($("saveSeq").value)}|${name}`);
  show("saveSheet", false);
});

// ── Bestaetigung per Schieber ────────────────────────────────────────────
let sheetAction = null;
function confirmAction(title, text, fn) {
  $("sheetTitle").textContent = title;
  $("sheetText").textContent = text;
  sheetAction = fn;
  resetSlider();
  show("sheet", true);
}
function closeSheet() { sheetAction = null; show("sheet", false); }
$("sheetCancel").addEventListener("click", closeSheet);

const slider = $("slider"), knob = slider.querySelector(".knob"), fill = slider.querySelector(".fill");
let dragX = null;
function resetSlider() { knob.style.left = "4px"; fill.style.width = "0"; }
slider.addEventListener("pointerdown", (e) => { dragX = e.clientX; slider.setPointerCapture(e.pointerId); });
slider.addEventListener("pointermove", (e) => {
  if (dragX === null) return;
  const max = slider.clientWidth - 64;
  const x = Math.max(0, Math.min(max, e.clientX - dragX));
  knob.style.left = 4 + x + "px";
  fill.style.width = x + 32 + "px";
});
const endDrag = (e) => {
  if (dragX === null) return;
  const max = slider.clientWidth - 64;
  const x = e.clientX - dragX;
  dragX = null;
  if (x >= max * 0.95 && sheetAction) {
    const fn = sheetAction;
    closeSheet();
    if (fresh() && body.me && body.me.ctl) fn();
    else toast("Anzeige nicht aktuell — nichts ausgeführt.", true);
  } else resetSlider();
};
slider.addEventListener("pointerup", endDrag);
slider.addEventListener("pointercancel", () => { dragX = null; resetSlider(); });

// ── Knoepfe ──────────────────────────────────────────────────────────────
const busy = (btn, fn) => async () => {
  btn.disabled = true;
  try { await fn(); } catch (e) { toast(e.message, true); } finally { btn.disabled = false; render(); }
};

$("btnPair").addEventListener("click", busy($("btnPair"), async () => {
  const name = $("pairName").value.trim() || "Handy";
  await pair(name, $("pairCode").value);
  toast("Gekoppelt.");
  await login();
}));
$("btnConnect").addEventListener("click", busy($("btnConnect"), async () => {
  if (!chars) await connect();
  await login();
}));
// Rueckfrage im Seitenstil (statt Browser-confirm)
let askAction = null;
function askSheet(title, text, okLabel, fn) {
  $("askTitle").textContent = title;
  $("askText").textContent = text;
  $("askOk").textContent = okLabel;
  askAction = fn;
  show("askSheet", true);
}
function closeAsk() { askAction = null; show("askSheet", false); }
$("askCancel").addEventListener("click", closeAsk);
$("askOk").addEventListener("click", () => { const f = askAction; closeAsk(); if (f) f(); });
$("btnForget").addEventListener("click", () => {
  askSheet("Kopplung löschen?", "Die Kopplung auf diesem Handy wird gelöscht. " +
           "Am PC das Gerät ebenfalls entfernen.", "Löschen", () => { saveCfg(null); render(); });
});
$("btnDisconnect").addEventListener("click", () => disconnect());

$("estop").addEventListener("click", (ev) => {
  if (!sess) { toast("Keine Verbindung — Controller oder Fernbedienung benutzen!", true); return; }
  cmd("estop", undefined, performance.timeOrigin + ev.timeStamp);
  if (navigator.vibrate) navigator.vibrate(200);
});
$("btnTake").addEventListener("click", () => cmd(body && body.me && body.me.ctl ? "release" : "take"));
$("btnStopMove").addEventListener("click", () => cmd("cancel"));
$("btnSeqNext").addEventListener("click", () => cmd("seq_next"));
$("btnSeqAuto").addEventListener("click", () => cmd("seq_mode", "auto"));
$("btnSeqStep").addEventListener("click", () => cmd("seq_mode", "step"));
$("btnAck").addEventListener("click", () => {
  const st = (body && body.st) || {};
  confirmAction(st.estop ? "NOT-HALT quittieren" : "Start",
    st.sim ? "Quittiert den NOT-HALT. Danach oben einen Modus wählen."
      : "Roboter im Blick, Umfeld frei? Steht der G1 in Damp, schaltet er dabei auf Preparation und wird steif.",
    () => cmd("ack"));
});
$("btnDamp").addEventListener("click", () => confirmAction("Damp",
  "Der G1 wird komplett schlaff und sackt in den Kran.", () => cmd("loco", "damp")));
$("btnPrep").addEventListener("click", () => confirmAction("Preparation",
  "Der G1 wird steif und richtet sich auf. Kran gesichert?", () => cmd("loco", "preparation")));
$("btnWalkFsm").addEventListener("click", () => confirmAction("Walk",
  "Nur mit gelockertem Kran und Bodenkontakt. Der G1 balanciert danach selbst.", () => cmd("loco", "walk")));
$("btnModeWalk").addEventListener("click", () => confirmAction("GEHEN",
  "Die Arme fahren in die Lauf-Pose. Gehen dann mit dem Controller (L2).", () => cmd("mode", "walk")));
$("btnModeGrasp").addEventListener("click", () => confirmAction("GREIFEN",
  "Die Arme werden aktiv geregelt.", () => cmd("mode", "grasp")));
$("btnHandsOpen").addEventListener("click", () => cmd("hand", "open"));
$("btnHandsClose").addEventListener("click", () => cmd("hand", "close"));
$("btnLeftClose").addEventListener("click", () => cmd("hand", "left_close"));
$("btnRightClose").addEventListener("click", () => cmd("hand", "right_close"));
$("btnSafe").addEventListener("click", () => confirmAction("Sichere Pose",
  "Die Arme fahren geplant in die »Sichere Pose«.", () => cmd("safe")));
$("btnHome").addEventListener("click", () => confirmAction("Grundstellung",
  "Die Arme fahren neben den Körper.", () => cmd("home")));

// Version der Handy-Seite; muss zu CACHE in sw.js passen. Kein Auto-Update: eine neue Version
// wartet im Hintergrund, bis hier »Aktualisieren« getippt wird.
const VERSION = "v13";

// Messmodus: letzte NOT-HALT-Zeiten unten auf der Seite (nur Handy-Uhr)
function messShow() {
  let el = $("messInfo");
  if (!el) {
    el = document.createElement("pre");
    el.id = "messInfo";
    el.style.cssText = "font-size:12px;white-space:pre-wrap;margin:8px;opacity:.85";
    document.body.appendChild(el);
  }
  const f = (a, b) => (a != null && b != null ? (b - a).toFixed(1) : "–");
  const rows = [...mEstop.values()].slice(-5).map((e, k) =>
    `#${k + 1}  Klick→Senden ${f(e.tc, e.ts)} ms  Schreiben ${f(e.ts, e.tw)} ms  Klick→Antwort ${f(e.tc, e.tr)} ms`);
  el.textContent = "Messmodus (V8 Handy)\n" + rows.join("\n");
}
if (MESS) messShow();
$("version").textContent = `Handy-Seite ${VERSION}`;
if ("serviceWorker" in navigator) {
  navigator.serviceWorker.register("sw.js", { updateViaCache: "none" }).then((reg) => {
    const offer = () => { if (reg.waiting && navigator.serviceWorker.controller) $("updateBar").classList.remove("hidden"); };
    offer();
    reg.addEventListener("updatefound", () => {
      const w = reg.installing;
      if (w) w.addEventListener("statechange", () => { if (w.state === "installed") offer(); });
    });
    $("btnUpdate").addEventListener("click", () => {
      if (!reg.waiting) return;
      navigator.serviceWorker.addEventListener("controllerchange", () => location.reload(), { once: true });
      reg.waiting.postMessage({ type: "activate" });
    });
  }).catch(() => {});
}
render();
