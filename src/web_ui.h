#pragma once
#include <pgmspace.h>

const char PAGE[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="id">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>BalanceBot WiFi — Tuning &amp; Kontrol (MPU6050 + L298N)</title>
<style>
  :root{--bg:#0b1220;--card:#111a2e;--bd:#233252;--fg:#e2e8f0;--mut:#94a3b8;--pri:#3b82f6;--ok:#10b981;--warn:#f59e0b;--err:#ef4444}
  *{box-sizing:border-box}
  body{margin:0;padding:10px;background:var(--bg);color:var(--fg);font-family:system-ui,-apple-system,sans-serif;font-size:14px}
  .wrap{max-width:1120px;margin:0 auto;display:grid;gap:10px}
  .hdr{display:flex;flex-wrap:wrap;gap:8px;align-items:center;justify-content:space-between;background:var(--card);border:1px solid var(--bd);border-radius:10px;padding:10px 12px}
  .title{font-weight:700;font-size:15px}
  .badge{display:inline-flex;align-items:center;gap:6px;padding:4px 10px;border-radius:999px;font-size:12px;font-weight:600;background:#1e293b}
  .dot{width:8px;height:8px;border-radius:50%;background:var(--mut)}
  .grid{display:grid;grid-template-columns:1fr;gap:10px}
  @media(min-width:860px){.grid{grid-template-columns:1.15fr 0.85fr}}
  .card{background:var(--card);border:1px solid var(--bd);border-radius:10px;padding:12px}
  h2{margin:0 0 8px;font-size:14px;display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap}
  .sub{font-size:11px;color:var(--mut);font-weight:400}
  .row{display:flex;flex-wrap:wrap;gap:6px;align-items:center}
  button{background:#1e293b;color:var(--fg);border:1px solid var(--bd);border-radius:8px;padding:8px 11px;font-size:12px;font-weight:600;cursor:pointer;touch-action:manipulation;user-select:none}
  button:active{transform:scale(.97)}
  button.pri{background:var(--pri);border-color:var(--pri);color:#fff}
  button.ok{background:var(--ok);border-color:var(--ok);color:#042f2e}
  button.err{background:var(--err);border-color:var(--err);color:#fff}
  button.warn{background:var(--warn);border-color:var(--warn);color:#1f1600}
  .stats{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin-bottom:8px}
  @media(max-width:500px){.stats{grid-template-columns:repeat(2,1fr)}}
  .st{background:#0b1220;border:1px solid var(--bd);border-radius:8px;padding:6px 8px}
  .st .k{font-size:11px;color:var(--mut)}
  .st .v{font-family:monospace;font-size:14px;font-weight:700;margin-top:2px}
  canvas{width:100%;height:175px;display:block;background:#0b1220;border:1px solid var(--bd);border-radius:8px}
  .legend{display:flex;flex-wrap:wrap;gap:10px;margin:6px 0;font-size:11px;color:var(--mut)}
  .lg{display:inline-flex;align-items:center;gap:4px}
  .sw{width:10px;height:3px;border-radius:2px;display:inline-block}
  .param{padding:7px 0;border-bottom:1px solid #1b2844}
  .param:last-child{border-bottom:0}
  .ptop{display:flex;justify-content:space-between;align-items:center;gap:6px;margin-bottom:4px;font-size:12px}
  .pctrl{display:flex;align-items:center;gap:6px}
  input[type=range]{flex:1;accent-color:var(--pri);height:22px;margin:0}
  input[type=number],input[type=text],select{background:#0b1220;color:var(--fg);border:1px solid var(--bd);border-radius:6px;padding:4px 6px;font-size:12px}
  input[type=number]{width:72px;font-family:monospace;text-align:right}
  .smbtn{padding:3px 8px;font-size:12px;border-radius:6px}
  .ctrlbox{display:grid;grid-template-columns:1fr 1fr;gap:12px;align-items:center}
  @media(max-width:480px){.ctrlbox{grid-template-columns:1fr}}
  .joy-wrap{display:flex;flex-direction:column;align-items:center;gap:6px}
  .joy{position:relative;width:154px;height:154px;border-radius:50%;background:#0b1220;border:2px solid var(--bd);touch-action:none;user-select:none}
  .joy-cross-h{position:absolute;left:10%;right:10%;top:50%;height:1px;background:#233252}
  .joy-cross-v{position:absolute;top:10%;bottom:10%;left:50%;width:1px;background:#233252}
  .knob{position:absolute;width:54px;height:54px;border-radius:50%;background:var(--pri);border:2px solid #93c5fd;left:50%;top:50%;transform:translate(-50%,-50%);pointer-events:none;box-shadow:0 4px 12px rgba(0,0,0,.5)}
  .dpad{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;max-width:210px;margin:0 auto;touch-action:none;user-select:none}
  .dpad button{height:46px;font-size:14px;padding:0}
  .dpad .empty{visibility:hidden}
  .slot{display:flex;align-items:center;justify-content:space-between;gap:6px;padding:6px 8px;border:1px solid var(--bd);border-radius:8px;margin-top:6px;font-size:12px;background:#0b1220}
  .slot.act{border-color:var(--pri)}
  .tabs{display:flex;gap:6px;margin-bottom:8px}
  .tab{flex:1;text-align:center;padding:7px;border-radius:8px;background:#0b1220;border:1px solid var(--bd);cursor:pointer;font-size:12px;font-weight:600}
  .tab.on{background:var(--pri);border-color:var(--pri);color:#fff}
  .hide{display:none}
  .note{font-size:11px;color:var(--mut);background:#0b1220;border:1px solid var(--bd);border-radius:8px;padding:6px 8px;margin-bottom:8px;line-height:1.4}
</style>
</head>
<body>
<div class="wrap">
  <div class="hdr">
    <div>
      <div class="title">BalanceBot WiFi — Tuning &amp; Kontrol Real-Time (BBT8)</div>
      <div class="sub">MPU6050 (SDA21/SCL22) • L298N (ENA25/ENB33) • 200 Hz FreeRTOS • RAM Live &amp; NVS</div>
    </div>
    <div class="row">
      <span class="badge"><span id="stDot" class="dot"></span><span id="stTxt">DISARMED</span></span>
      <button class="ok" onclick="cmd('arm')">ARM</button>
      <button class="err" onclick="cmd('stop')">STOP</button>
      <button onclick="cmd('zero')">Set Zero</button>
      <button onclick="cmd('recal')">Kalibrasi</button>
      <button class="pri" onclick="cmd('savenow')">Simpan NVS</button>
      <button onclick="cmd('test')">Tes Motor</button>
    </div>
  </div>

  <div class="grid">
    <!-- Kolom Kiri: Telemetri + Kontroler + Manual PWM -->
    <div style="display:grid;gap:10px;align-content:start">
      <div class="card">
        <h2>Telemetri Real-Time <span class="sub" id="pidRead">P:0 I:0 D:0 V:0 | trimA:0.00°</span></h2>
        <div class="stats">
          <div class="st"><div class="k">Pitch</div><div class="v" id="vPitch">0.00°</div></div>
          <div class="st"><div class="k">Setpoint</div><div class="v" id="vSp">0.00°</div></div>
          <div class="st"><div class="k">vhat (est)</div><div class="v" id="vVhat">0.00 rad/s</div></div>
          <div class="st"><div class="k">Vbat</div><div class="v" id="vVbat">-- V</div></div>
          <div class="st"><div class="k">PWM Kiri</div><div class="v" id="vPwmL">0</div></div>
          <div class="st"><div class="k">PWM Kanan</div><div class="v" id="vPwmR">0</div></div>
        </div>
        <canvas id="chart"></canvas>
        <div class="legend">
          <span class="lg"><span class="sw" style="background:#38bdf8"></span>Pitch (±35°)</span>
          <span class="lg"><span class="sw" style="background:#f59e0b"></span>Setpoint (±35°)</span>
          <span class="lg"><span class="sw" style="background:#f472b6"></span>vhat (±15)</span>
          <span class="lg"><span class="sw" style="background:#10b981"></span>PWM L (±255)</span>
          <span class="lg"><span class="sw" style="background:#a855f7"></span>PWM R (±255)</span>
        </div>
        <div class="row" style="justify-content:space-between;margin-top:4px">
          <div class="row">
            <button id="btnRec" class="smbtn" onclick="toggleRec()">Rekam CSV: OFF</button>
            <button class="smbtn pri" onclick="downloadCsv()">Download CSV</button>
            <span id="lblRec" class="sub" style="font-family:monospace">0 baris</span>
          </div>
          <div class="row">
            <span class="sub">Refresh</span>
            <input type="range" id="slPoll" min="35" max="250" step="5" value="85" style="width:95px" oninput="setPollMs(this.value)">
            <span id="lblPoll" class="sub" style="font-family:monospace;width:42px;text-align:right">85 ms</span>
          </div>
        </div>
      </div>

      <!-- Kontroler Web -->
      <div class="card">
        <h2>Kontroler Robot <span class="sub" id="drvStat">Idle (WASD / Panah / Touch)</span></h2>
        <div class="ctrlbox">
          <div class="joy-wrap">
            <div class="joy" id="joy">
              <div class="joy-cross-h"></div>
              <div class="joy-cross-v"></div>
              <div class="knob" id="knob"></div>
            </div>
            <div class="sub">Joystick Analog (Tahan &amp; Geser)</div>
          </div>
          <div>
            <div class="dpad">
              <span class="empty"></span>
              <button id="btnF">▲</button>
              <span class="empty"></span>
              <button id="btnL">◀</button>
              <button class="err" id="btnStop">■</button>
              <button id="btnR">▶</button>
              <span class="empty"></span>
              <button id="btnB">▼</button>
              <span class="empty"></span>
            </div>
            <div class="sub" style="text-align:center;margin-top:6px">Tahan tombol atau gunakan keyboard W/A/S/D</div>
          </div>
        </div>
      </div>

      <!-- Set PWM Masing-masing Motor -->
      <div class="card">
        <h2>Tes / Set PWM Masing-Masing Motor <span class="sub">Raw PWM (-255..+255)</span></h2>
        <div class="note">Angkat roda dari lantai. Mode ini mengirim PWM mentah (tanpa deadzone &amp; tanpa kompensasi baterai) sehingga nilai saat roda mulai berputar dapat langsung dipakai sebagai <b>dzL</b> / <b>dzR</b>.</div>
        <div class="row" style="margin-bottom:8px">
          <button id="btnManToggle" onclick="toggleManual()">Mode PWM Manual: OFF</button>
          <button class="err" onclick="stopManual()">Stop Kedua Motor (0)</button>
        </div>
        <div class="param">
          <div class="ptop"><span>Motor Kiri Raw PWM</span><span id="lblManL" style="font-family:monospace">0</span></div>
          <div class="pctrl">
            <input type="range" id="slManL" min="-255" max="255" step="1" value="0" oninput="setManual('l',this.value)">
            <input type="number" id="numManL" min="-255" max="255" step="1" value="0" onchange="setManual('l',this.value)">
          </div>
        </div>
        <div class="param">
          <div class="ptop"><span>Motor Kanan Raw PWM</span><span id="lblManR" style="font-family:monospace">0</span></div>
          <div class="pctrl">
            <input type="range" id="slManR" min="-255" max="255" step="1" value="0" oninput="setManual('r',this.value)">
            <input type="number" id="numManR" min="-255" max="255" step="1" value="0" onchange="setManual('r',this.value)">
          </div>
        </div>
      </div>
    </div>

    <!-- Kolom Kanan: Tuning Kontrol Real-Time + Profil NVS & Arah HW -->
    <div style="display:grid;gap:10px;align-content:start">
      <div class="card">
        <div class="tabs">
          <div class="tab on" id="tPid" onclick="showTab('pid')">Kontrol &amp; PWM Real-Time</div>
          <div class="tab" id="tSlot" onclick="showTab('slot')">Profil NVS &amp; Arah HW</div>
        </div>

        <div id="panePid">
          <div class="row" style="justify-content:space-between;margin-bottom:6px">
            <span class="sub">Geser/ketik langsung aktif di RAM (tanpa tulis flash)</span>
            <button class="smbtn" onclick="cmd('reset')">Reset Default</button>
          </div>
          <div id="params"></div>
        </div>

        <div id="paneSlot" class="hide">
          <h2>Arah Hardware &amp; Orientasi IMU</h2>
          <div class="note">Mengubah arah/sumbu otomatis mendisarm robot demi keamanan. Setelah mengubah tanda/sumbu IMU, tekan <b>Kalibrasi</b> saat robot diam.</div>
          <div class="row" id="hwBox" style="margin-bottom:10px"></div>

          <h2>Simpan Setelan ke Memori (NVS)</h2>
          <div class="row" style="margin-bottom:8px">
            <input type="text" id="slotName" placeholder="Nama profil (mis: Tuned-1)" maxlength="15" style="flex:1">
            <select id="slotPick"></select>
            <button class="pri" onclick="saveSlot()">Simpan</button>
          </div>
          <div id="slots"></div>
        </div>
      </div>
    </div>
  </div>
</div>

<script>
const META = [
  {k:0,  n:"Kp (Proporsional)",          min:0,    max:150,  step:1,    d:1},
  {k:1,  n:"Ki (Integral)",              min:0,    max:60,   step:0.5,  d:1},
  {k:2,  n:"Kd (Derivatif Gyro)",        min:0,    max:5.0,  step:0.05, d:2},
  {k:3,  n:"Kv (Peredam Diam)",          min:0,    max:40,   step:0.5,  d:1},
  {k:4,  n:"kt (Auto-Trim vhat)",        min:-1.0, max:1.0,  step:0.01, d:2},
  {k:5,  n:"Setpoint Sudut (°)",         min:-10,  max:10,   step:0.05, d:2},
  {k:6,  n:"Deadzone Kiri (dzL)",        min:0,    max:180,  step:1,    d:0},
  {k:7,  n:"kvDrive (Peredam Jalan)",    min:0,    max:80,   step:1,    d:1},
  {k:8,  n:"Deadzone Kanan (dzR)",       min:0,    max:180,  step:1,    d:0},
  {k:9,  n:"yawKp (Koreksi Lurus Z)",    min:-5,   max:5,    step:0.1,  d:2},
  {k:10, n:"Sudut Jalan (maxLean °)",    min:0,    max:4.0,  step:0.05, d:2},
  {k:11, n:"Kekuatan Belok (maxTurn)",   min:0,    max:150,  step:1,    d:0},
  {k:12, n:"iLimit (Batas Integral)",    min:0,    max:5.0,  step:0.1,  d:2},
  {k:13, n:"Speed (%)",                  min:10,   max:100,  step:5,    d:0},
  {k:14, n:"Timeout Remote (ms)",        min:200,  max:1500, step:50,   d:0}
];
const HW_NAMES = ["Motor Kiri", "Motor Kanan", "Arah Maju", "Arah Belok", "Tanda IMU", "Mode PWM", "Sumbu IMU"];
let state = { v:[], hw:[1,1,1,1,1,1,0], act:-1, slots:[], man:0, ml:0, mr:0 };
let draggingK = -1;
const sendTimers = {};

function buildParams() {
  const box = document.getElementById("params");
  box.innerHTML = "";
  META.forEach(m => {
    const div = document.createElement("div");
    div.className = "param";
    div.innerHTML = `
      <div class="ptop">
        <span>${m.n}</span>
        <span class="sub">[${m.min} .. ${m.max}]</span>
      </div>
      <div class="pctrl">
        <button class="smbtn" onclick="nudge(${m.k},${-m.step})">-</button>
        <input type="range" id="r${m.k}" min="${m.min}" max="${m.max}" step="${m.step}">
        <button class="smbtn" onclick="nudge(${m.k},${m.step})">+</button>
        <input type="number" id="n${m.k}" min="${m.min}" max="${m.max}" step="${m.step}">
      </div>`;
    box.appendChild(div);
    const rng = document.getElementById("r"+m.k);
    const num = document.getElementById("n"+m.k);
    rng.addEventListener("pointerdown", () => { draggingK = m.k; });
    rng.addEventListener("pointerup",   () => { draggingK = -1; });
    rng.addEventListener("input", () => {
      const val = parseFloat(rng.value);
      num.value = val.toFixed(m.d);
      streamParam(m.k, val);
    });
    rng.addEventListener("change", () => {
      draggingK = -1;
      const val = parseFloat(rng.value);
      num.value = val.toFixed(m.d);
      sendParamNow(m.k, val);
    });
    num.addEventListener("change", () => {
      const val = Math.max(m.min, Math.min(m.max, parseFloat(num.value) || 0));
      num.value = val.toFixed(m.d);
      rng.value = val;
      sendParamNow(m.k, val);
    });
  });

  const sel = document.getElementById("slotPick");
  sel.innerHTML = `<option value="-1">Slot Kosong Otomatis</option>`;
  for (let i = 0; i < 10; i++) sel.innerHTML += `<option value="${i}">Slot ${i+1}</option>`;
}

function nudge(k, delta) {
  const m = META[k];
  const cur = parseFloat(document.getElementById("n"+k).value) || 0;
  const val = Math.max(m.min, Math.min(m.max, +(cur + delta).toFixed(4)));
  document.getElementById("r"+k).value = val;
  document.getElementById("n"+k).value = val.toFixed(m.d);
  sendParamNow(k, val);
}

function sendParamNow(k, v) {
  state.v[k] = v;
  fetch(`/api/set?k=${k}&v=${v}`).catch(()=>{});
}

function streamParam(k, v) {
  state.v[k] = v;
  if (sendTimers[k]) return;
  sendTimers[k] = setTimeout(() => {
    sendTimers[k] = null;
    sendParamNow(k, state.v[k]);
  }, 45);
}

function applyState(st) {
  state = st;
  META.forEach(m => {
    if (draggingK === m.k) return;
    const val = st.v[m.k];
    if (val === undefined) return;
    document.getElementById("r"+m.k).value = val;
    document.getElementById("n"+m.k).value = Number(val).toFixed(m.d);
  });

  const hb = document.getElementById("hwBox");
  hb.innerHTML = "";
  st.hw.forEach((val, idx) => {
    const b = document.createElement("button");
    if (idx === 5) {
      b.textContent = `${HW_NAMES[idx]}: ${val > 0 ? "Virtual-Jumper (IN)" : "ENA/ENB (Fast)"}`;
    } else if (idx === 6) {
      b.textContent = `${HW_NAMES[idx]}: ${val === 0 ? "X (ay/gx)" : "Y (-ax/gy)"}`;
    } else {
      b.textContent = `${HW_NAMES[idx]}: ${val > 0 ? "Normal" : "Balik"}`;
    }
    b.className = val > 0 ? "" : "warn";
    b.onclick = () => fetch(`/api/hw?k=${idx}`).then(r=>r.json()).then(applyState);
    hb.appendChild(b);
  });

  updateManualUI(st.man, st.ml, st.mr);

  const sl = document.getElementById("slots");
  sl.innerHTML = "";
  st.slots.forEach((s, i) => {
    const d = document.createElement("div");
    d.className = "slot" + (st.act === i ? " act" : "");
    if (!s) {
      d.innerHTML = `<span class="sub">Slot ${i+1} — Kosong</span>`;
    } else {
      d.innerHTML = `
        <span><b>#${i+1} ${s.n}</b> <span class="sub">(Kp:${s.v[0]} Kd:${s.v[2]} Kv:${s.v[3]} dz:${s.v[6]}/${s.v[8]})</span></span>
        <span class="row">
          <button class="smbtn pri" onclick="loadSlot(${i})">Muat</button>
          <button class="smbtn err" onclick="delSlot(${i})">Hapus</button>
        </span>`;
    }
    sl.appendChild(d);
  });
}

function refreshState() { fetch("/api/state").then(r=>r.json()).then(applyState).catch(()=>{}); }
function cmd(c) { fetch("/api/cmd?c="+c).then(r=>r.json()).then(applyState).catch(()=>{}); }
function loadSlot(i) { fetch("/api/load?slot="+i).then(r=>r.json()).then(applyState); }
function delSlot(i)  { fetch("/api/del?slot="+i).then(r=>r.json()).then(applyState); }
function saveSlot() {
  const slot = document.getElementById("slotPick").value;
  const name = encodeURIComponent(document.getElementById("slotName").value.trim());
  fetch(`/api/save?slot=${slot}&name=${name}`).then(r=>r.json()).then(applyState);
}

// --- Manual Raw PWM per Motor ---
let manTimer = null;
function updateManualUI(on, l, r) {
  state.man = on ? 1 : 0; state.ml = l; state.mr = r;
  const btn = document.getElementById("btnManToggle");
  btn.textContent = "Mode PWM Manual: " + (on ? "ON" : "OFF");
  btn.className = on ? "warn" : "";
  document.getElementById("slManL").value = l;
  document.getElementById("numManL").value = l;
  document.getElementById("lblManL").textContent = l;
  document.getElementById("slManR").value = r;
  document.getElementById("numManR").value = r;
  document.getElementById("lblManR").textContent = r;
}
function sendManual(on, l, r) {
  updateManualUI(on, l, r);
  if (manTimer) clearTimeout(manTimer);
  manTimer = setTimeout(() => {
    fetch(`/api/manual?on=${on?1:0}&l=${l}&r=${r}`).catch(()=>{});
  }, 25);
}
function toggleManual() { sendManual(!state.man, state.ml, state.mr); }
function stopManual() { sendManual(state.man, 0, 0); }
function setManual(side, val) {
  const v = Math.max(-255, Math.min(255, parseInt(val, 10) || 0));
  const l = side === "l" ? v : state.ml;
  const r = side === "r" ? v : state.mr;
  sendManual(true, l, r);
}

// --- Kontroler Drive dengan Heartbeat ---
let drvX = 0, drvY = 0, drvTimer = null, drvLastHb = 0;
function sendDriveNow() {
  document.getElementById("drvStat").textContent =
    (drvX === 0 && drvY === 0) ? "Idle (WASD / Panah / Touch)" : `X:${drvX.toFixed(2)} Y:${drvY.toFixed(2)}`;
  fetch(`/api/drive?x=${drvX.toFixed(2)}&y=${drvY.toFixed(2)}`).catch(()=>{});
}
function setDrive(x, y) {
  drvX = x; drvY = y;
  sendDriveNow();
  const hbMs = Math.min(120, Math.max(40, Math.floor((state.v[14] || 450) / 3)));
  if (x === 0 && y === 0) {
    if (drvTimer) { clearInterval(drvTimer); drvTimer = null; }
  } else if (!drvTimer || drvLastHb !== hbMs) {
    if (drvTimer) clearInterval(drvTimer);
    drvLastHb = hbMs;
    drvTimer = setInterval(sendDriveNow, hbMs);
  }
}

const joy = document.getElementById("joy"), knob = document.getElementById("knob");
let joyActive = false;
function updateJoy(e) {
  const rect = joy.getBoundingClientRect();
  const cx = rect.left + rect.width / 2, cy = rect.top + rect.height / 2;
  const maxR = rect.width * 0.36;
  let dx = e.clientX - cx, dy = e.clientY - cy;
  const dist = Math.hypot(dx, dy);
  if (dist > maxR) { dx = dx / dist * maxR; dy = dy / dist * maxR; }
  knob.style.transform = `translate(calc(-50% + ${dx}px), calc(-50% + ${dy}px))`;
  setDrive(+(dx / maxR).toFixed(2), +(-dy / maxR).toFixed(2));
}
joy.addEventListener("pointerdown", e => { joyActive = true; joy.setPointerCapture(e.pointerId); updateJoy(e); });
joy.addEventListener("pointermove", e => { if (joyActive) updateJoy(e); });
function releaseJoy() {
  if (!joyActive) return;
  joyActive = false;
  knob.style.transform = "translate(-50%,-50%)";
  setDrive(0, 0);
}
joy.addEventListener("pointerup", releaseJoy);
joy.addEventListener("pointercancel", releaseJoy);

function bindBtn(id, x, y) {
  const b = document.getElementById(id);
  b.addEventListener("pointerdown", e => { e.preventDefault(); b.setPointerCapture(e.pointerId); setDrive(x, y); });
  b.addEventListener("pointerup",     () => setDrive(0, 0));
  b.addEventListener("pointercancel", () => setDrive(0, 0));
}
bindBtn("btnF", 0, 1); bindBtn("btnB", 0, -1);
bindBtn("btnL", -1, 0); bindBtn("btnR", 1, 0);
document.getElementById("btnStop").addEventListener("click", () => setDrive(0, 0));

const keysDown = new Set();
function syncKeys() {
  if (document.activeElement && ["INPUT","SELECT","TEXTAREA"].includes(document.activeElement.tagName)) return;
  let x = 0, y = 0;
  if (keysDown.has("KeyW") || keysDown.has("ArrowUp"))    y += 1;
  if (keysDown.has("KeyS") || keysDown.has("ArrowDown"))  y -= 1;
  if (keysDown.has("KeyA") || keysDown.has("ArrowLeft"))  x -= 1;
  if (keysDown.has("KeyD") || keysDown.has("ArrowRight")) x += 1;
  setDrive(x, y);
}
window.addEventListener("keydown", e => {
  if (["KeyW","KeyA","KeyS","KeyD","ArrowUp","ArrowDown","ArrowLeft","ArrowRight"].includes(e.code)) {
    if (!keysDown.has(e.code)) { keysDown.add(e.code); syncKeys(); }
  }
});
window.addEventListener("keyup", e => { if (keysDown.delete(e.code)) syncKeys(); });
window.addEventListener("blur", () => { keysDown.clear(); releaseJoy(); setDrive(0, 0); });

// --- Tabs ---
function showTab(t) {
  document.getElementById("panePid").classList.toggle("hide", t !== "pid");
  document.getElementById("paneSlot").classList.toggle("hide", t !== "slot");
  document.getElementById("tPid").classList.toggle("on", t === "pid");
  document.getElementById("tSlot").classList.toggle("on", t === "slot");
}

// --- CSV Recorder ---
let recOn = false;
let csvRows = [];
function toggleRec() {
  recOn = !recOn;
  if (recOn) csvRows = [];
  const b = document.getElementById("btnRec");
  b.textContent = "Rekam CSV: " + (recOn ? "ON" : "OFF");
  b.className = recOn ? "smbtn err" : "smbtn";
  document.getElementById("lblRec").textContent = csvRows.length + " baris";
}
function downloadCsv() {
  if (!csvRows.length) return;
  const hdr = "ms,angle,rate,vhat,out,trimAuto,pwmL,pwmR,state\n";
  const blob = new Blob([hdr + csvRows.join("\n") + "\n"], {type: "text/csv"});
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = "sbr_log.csv";
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  URL.revokeObjectURL(url);
}

// --- Chart & Telemetry Polling ---
// Tuple s[]: [0:ms, 1:pitch, 2:sp, 3:rate, 4:vhat, 5:p, 6:i, 7:d, 8:v, 9:pwmL, 10:pwmR, 11:trimAuto, 12:state]
let seq = 0, pollMs = 85;
function setPollMs(v) {
  pollMs = Math.max(35, Math.min(250, parseInt(v, 10) || 85));
  document.getElementById("lblPoll").textContent = pollMs + " ms";
}
const hist = [];
const cvs = document.getElementById("chart"), ctx = cvs.getContext("2d");

function drawChart() {
  const dpr = window.devicePixelRatio || 1;
  const r = cvs.getBoundingClientRect();
  if (cvs.width !== Math.round(r.width * dpr)) {
    cvs.width = Math.round(r.width * dpr);
    cvs.height = Math.round(175 * dpr);
  }
  const W = cvs.width, H = cvs.height;
  ctx.fillStyle = "#0b1220"; ctx.fillRect(0, 0, W, H);
  ctx.strokeStyle = "#1e293b"; ctx.lineWidth = dpr;
  ctx.beginPath(); ctx.moveTo(0, H/2); ctx.lineTo(W, H/2); ctx.stroke();

  if (hist.length < 2) return;
  const plot = (idx, scale, col) => {
    ctx.strokeStyle = col; ctx.lineWidth = 1.6 * dpr; ctx.beginPath();
    hist.forEach((s, i) => {
      const x = (i / 140) * W, y = H/2 - (s[idx] / scale) * (H * 0.44);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
  };
  plot(9,  255, "#10b981"); // PWM L
  plot(10, 255, "#a855f7"); // PWM R
  plot(4,  15,  "#f472b6"); // vhat
  plot(2,  35,  "#f59e0b"); // Setpoint
  plot(1,  35,  "#38bdf8"); // Pitch
}

function pollData() {
  fetch("/api/data?since=" + seq).then(r => r.json()).then(d => {
    seq = d.seq;
    if (d.s.length) {
      d.s.forEach(pt => {
        hist.push(pt);
        if (hist.length > 140) hist.shift();
        if (recOn && csvRows.length < 3000) {
          const out = (pt[5] + pt[6] + pt[7] + pt[8]).toFixed(1);
          csvRows.push(`${pt[0]},${pt[1]},${pt[3]},${pt[4]},${out},${pt[11]},${Math.round(pt[9])},${Math.round(pt[10])},${pt[12]}`);
        }
      });
      if (recOn) document.getElementById("lblRec").textContent = csvRows.length + " baris";
      const last = d.s[d.s.length - 1];
      document.getElementById("vPitch").textContent = last[1].toFixed(2) + "°";
      document.getElementById("vSp").textContent    = last[2].toFixed(2) + "°";
      document.getElementById("vVhat").textContent  = last[4].toFixed(2) + " rad/s";
      document.getElementById("vPwmL").textContent  = Math.round(last[9]);
      document.getElementById("vPwmR").textContent  = Math.round(last[10]);
      document.getElementById("pidRead").textContent =
        `P:${last[5].toFixed(1)} I:${last[6].toFixed(1)} D:${last[7].toFixed(1)} V:${last[8].toFixed(1)} | trimA:${last[11].toFixed(2)}°`;
    }
    document.getElementById("vVbat").textContent = (d.vbat > 3.0) ? (d.vbat.toFixed(2) + " V") : "N/A";
    const dot = document.getElementById("stDot"), txt = document.getElementById("stTxt");
    if (d.man || d.state === 4) { dot.style.background = "#f59e0b"; txt.textContent = "PWM MANUAL"; }
    else if (d.state === 3)     { dot.style.background = "#ef4444"; txt.textContent = "BATERAI LEMAH"; }
    else if (!d.armed)          { dot.style.background = "#94a3b8"; txt.textContent = "STOP"; }
    else if (d.state === 2)     { dot.style.background = "#ef4444"; txt.textContent = "JATUH"; }
    else if (d.state === 1)     { dot.style.background = "#10b981"; txt.textContent = "AKTIF"; }
    else                        { dot.style.background = "#38bdf8"; txt.textContent = "DISARMED (Tegakkan 1s)"; }
    drawChart();
  }).catch(()=>{}).finally(() => setTimeout(pollData, pollMs));
}

buildParams();
refreshState();
pollData();
</script>
</body>
</html>)rawliteral";
