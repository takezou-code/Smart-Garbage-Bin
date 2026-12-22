#pragma once
#include <Arduino.h>

// 將包含 JavaScript 的原始字串獨立放置於 .h 檔中，
// 避免 Arduino IDE 的 .ino 自動原型預處理器 (ctags) 誤判 JS 語法導致編譯錯誤。
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-Hant">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Smart Bin Dual-Board Console</title>
<style>
:root{--bg:#f4f6f9;--card:#fff;--text:#1f2937;--muted:#6b7280;--border:#e5e7eb;--pri:#1976d2;--ok:#2e7d32;--warn:#ef6c00;--teal:#00897b;--err:#c62828;}
*{box-sizing:border-box;}
body{font-family:system-ui,-apple-system,sans-serif;max-width:900px;margin:14px auto;padding:0 12px 24px;background:var(--bg);color:var(--text);}
h2{margin:6px 0 12px;font-size:21px;}
h3{margin:0 0 10px;font-size:16px;}
.card{background:var(--card);border-radius:12px;padding:14px;margin-bottom:14px;box-shadow:0 2px 8px rgba(0,0,0,.06);border:1px solid var(--border);}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:14px;}
.form-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(240px,1fr));gap:10px;}
.field{display:flex;flex-direction:column;gap:4px;}
.field.full{grid-column:1/-1;}
label{font-size:12px;font-weight:600;color:#374151;}
input[type=text],input[type=url],input[type=password],input[type=number],select{width:100%;padding:8px 10px;border:1px solid #d1d5db;border-radius:8px;font-size:14px;background:#fff;color:var(--text);}
select[size]{padding:4px;font-family:ui-monospace,Consolas,monospace;font-size:13px;}
.row{display:flex;gap:8px;align-items:center;flex-wrap:wrap;}
.btn{display:inline-block;padding:8px 14px;background:var(--pri);color:#fff;text-decoration:none;border:none;border-radius:8px;cursor:pointer;font-size:13px;font-weight:600;}
.btn-sm{padding:7px 10px;font-size:12px;background:#4b5563;color:#fff;border:none;border-radius:7px;cursor:pointer;}
.btn:disabled,.btn-sm:disabled{opacity:.5;cursor:not-allowed;}
.chk{display:inline-flex;align-items:center;gap:5px;font-size:12px;color:#374151;font-weight:500;}
img{width:100%;border-radius:8px;border:1px solid var(--border);display:block;margin:8px 0 0;background:#111;min-height:180px;object-fit:contain;}
.badge{display:inline-block;padding:3px 10px;border-radius:6px;font-weight:700;font-size:13px;background:#e3f2fd;color:#0d47a1;}
.badge.RECYCLE{background:#e8f5e9;color:#1b5e20;}
.badge.TRASH{background:#fff3e0;color:#e65100;}
.badge.ERR,.badge.UNKNOWN{background:#ffebee;color:#b71c1c;}
pre{background:#161b22;color:#e6edf3;padding:10px;border-radius:8px;white-space:pre-wrap;word-break:break-all;font-size:12.5px;line-height:1.45;margin:6px 0 0;}
#liveLog{max-height:280px;overflow-y:auto;}
.meta{font-size:12px;color:var(--muted);word-break:break-all;}
.status-msg{font-size:12.5px;margin-top:6px;padding:6px 10px;border-radius:7px;background:#f3f4f6;color:#374151;display:none;}
.status-msg.show{display:block;}
.status-msg.ok{background:#e8f5e9;color:#1b5e20;}
.status-msg.err{background:#ffebee;color:#b71c1c;}
p{margin:6px 0;font-size:14px;}
</style>
</head>
<body>
<h2>Smart Bin Dual-Board Console</h2>

<div class="card">
  <div class="row" style="margin-bottom:8px;">
    <button id="btnScan" class="btn" style="background:var(--ok);" onclick="triggerScan()">Trigger AI Scan</button>
    <button id="btnStream" class="btn" onclick="toggleStream()">Pause Live View</button>
    <button class="btn" style="background:var(--warn);" onclick="testSrv('T')">Test Trash (IO14)</button>
    <button class="btn" style="background:var(--teal);" onclick="testSrv('R')">Test Recyc (IO13)</button>
    <a class="btn" href="/raw" target="_blank" style="background:#546e7a;">Raw JSON</a>
  </div>
  <p>Provider: <b id="sProv">-</b> | Model: <b id="sModel">-</b></p>
  <p>Cam: <b id="sCam">-</b> | Servo PWM: <b id="sSrv">-</b> | Heap: <b id="sHeap">-</b> B</p>
  <p>Result: <span id="sCat" class="badge">NONE</span> &nbsp; Item: <b id="sItemEn">---</b> <span id="sItemZh" style="color:#555;"></span> &nbsp; HTTP: <b id="sHttp">-</b></p>
  <p>Scan #<b id="sCnt">0</b> | Image: <b id="sLen">0</b> B | Duration: <b id="sDur">0</b> ms</p>
  <p style="margin-bottom:2px;"><b>AI Parsed Reply:</b></p>
  <pre id="sReply">Loading...</pre>
</div>

<div class="card">
  <h3>AI Provider &amp; Auto Model Discovery</h3>
  <div class="form-grid">
    <div class="field">
      <label for="aiPreset">Provider Preset</label>
      <select id="aiPreset" onchange="applyPreset()">
        <option value="openrouter">OpenRouter (OpenAI Compat)</option>
        <option value="gemini">Google Gemini (Native API)</option>
        <option value="nvidia">NVIDIA NIM (OpenAI Compat)</option>
        <option value="openai_api">OpenAI (Official)</option>
        <option value="groq">Groq (OpenAI Compat)</option>
        <option value="custom">Custom OpenAI / Local Server</option>
      </select>
    </div>
    <div class="field">
      <label for="aiMode">API Protocol Format</label>
      <select id="aiMode" onchange="updateUrlPreview()">
        <option value="openai">OpenAI-Compatible (/chat/completions)</option>
        <option value="gemini">Gemini Native (:generateContent)</option>
      </select>
    </div>
    <div class="field full">
      <label for="aiBaseUrl">Base URL (supports https:// and local http://)</label>
      <input id="aiBaseUrl" type="url" placeholder="https://openrouter.ai/api/v1" oninput="updateUrlPreview()">
      <div id="urlPreview" class="meta"></div>
    </div>
    <div class="field full">
      <label for="aiKey">API Key <span id="keyStatus" class="meta"></span></label>
      <div class="row">
        <input id="aiKey" type="password" style="flex:1;min-width:180px;" placeholder="Enter new API key, or leave blank to keep saved key">
        <button type="button" class="btn-sm" id="btnShowKey" onclick="toggleKeyVis()">Show</button>
        <label class="chk"><input id="aiClearKey" type="checkbox"> Clear saved key</label>
      </div>
    </div>
    <div class="field">
      <label for="aiMaxTok">Max Output Tokens (64–2048)</label>
      <input id="aiMaxTok" type="number" min="64" max="2048" value="256">
      <div class="meta">Gemini native uses min 1024 ceiling for thinking safety.</div>
    </div>
    <div class="field" style="justify-content:center;">
      <label class="chk" style="margin-top:14px;"><input id="aiNoThink" type="checkbox"> Disable thinking (<code>chat_template_kwargs</code>)</label>
      <div class="meta">Turn ON for NVIDIA/Qwen; OFF for OpenRouter/OpenAI/Gemini.</div>
    </div>
  </div>

  <hr style="border:none;border-top:1px solid var(--border);margin:14px 0;">

  <div class="row" style="margin-bottom:8px;">
    <button id="btnProbe" type="button" class="btn" onclick="probeModels()">Probe Available Models</button>
    <label class="chk"><input id="chkVisOnly" type="checkbox" checked onchange="renderModelOptions()"> Vision likely</label>
    <label class="chk"><input id="chkFreeOnly" type="checkbox" onchange="renderModelOptions()"> :free only</label>
    <input id="modelSearch" type="text" style="flex:1;min-width:150px;" placeholder="Filter (e.g. gemma, flash, vl, free)" oninput="renderModelOptions()">
  </div>
  <div id="probeStatus" class="status-msg"></div>

  <div class="field" style="margin-top:8px;">
    <label for="modelList">Discovered Models (click to select — Vision &amp; :free ranked first)</label>
    <select id="modelList" size="6" onchange="pickModel()"></select>
  </div>

  <div class="field" style="margin-top:10px;">
    <label for="aiModel">Active Model ID (editable manually)</label>
    <input id="aiModel" type="text" placeholder="e.g. google/gemma-4-26b-a4b-it:free" oninput="updateUrlPreview()">
  </div>

  <div class="row" style="margin-top:12px;">
    <button id="btnSave" type="button" class="btn" style="background:var(--ok);" onclick="saveAiConfig()">Save &amp; Apply</button>
    <button type="button" class="btn" style="background:#757575;" onclick="resetAiConfig()">Reset Default</button>
  </div>
  <div id="saveStatus" class="status-msg"></div>
</div>

<div class="grid">
  <div class="card">
    <h3>1. Live Camera Preview</h3>
    <div class="meta" id="fpsInfo">Connecting live preview...</div>
    <img id="liveImg" alt="Live Preview">
  </div>
  <div class="card">
    <h3>2. Last Photo Sent to AI</h3>
    <div class="meta" id="lastMeta">No photo captured yet</div>
    <img id="lastImg" alt="Last Sent Photo">
  </div>
</div>

<div class="card">
  <h3>Live Dual-Board Log ([CAM] + [UNO])</h3>
  <pre id="liveLog">Loading logs...</pre>
</div>

<script>
const PRESETS = {
  openrouter: { mode:"openai", baseUrl:"https://openrouter.ai/api/v1", noThink:false, model:"google/gemma-4-26b-a4b-it:free", vis:true },
  gemini:     { mode:"gemini", baseUrl:"https://generativelanguage.googleapis.com/v1beta", noThink:false, model:"gemini-2.5-flash", vis:true },
  nvidia:     { mode:"openai", baseUrl:"https://integrate.api.nvidia.com/v1", noThink:true, model:"qwen/qwen4-35b-a3b", vis:false },
  openai_api: { mode:"openai", baseUrl:"https://api.openai.com/v1", noThink:false, model:"gpt-4o-mini", vis:false },
  groq:       { mode:"openai", baseUrl:"https://api.groq.com/openai/v1", noThink:false, model:"", vis:false },
  custom:     { mode:"openai", baseUrl:"", noThink:false, model:"", vis:false }
};

let streamActive = true, lastSeenScan = -1, frameTimes = [], liveTimer = null;
let probedModels = [], savedOrigin = "", savedHasKey = false, savedKeyMask = "";
const liveImg = document.getElementById("liveImg"), fpsInfo = document.getElementById("fpsInfo");

function scheduleNextFrame(ms){ clearTimeout(liveTimer); if(streamActive) liveTimer = setTimeout(loadLiveFrame, ms); }
function loadLiveFrame(){ if(!streamActive) return; liveImg.src = "/live.jpg?t=" + Date.now(); }
liveImg.onload = () => {
  const now = performance.now();
  frameTimes.push(now);
  frameTimes = frameTimes.filter(t => now - t < 2000);
  fpsInfo.textContent = "Streaming (~" + (frameTimes.length / 2).toFixed(1) + " FPS)";
  scheduleNextFrame(250);
};
liveImg.onerror = () => {
  fpsInfo.textContent = "Paused (Camera busy, scanning, or probing...)";
  scheduleNextFrame(1000);
};

function toggleStream(){
  streamActive = !streamActive;
  document.getElementById("btnStream").textContent = streamActive ? "Pause Live View" : "Resume Live View";
  if(streamActive){ fpsInfo.textContent = "Resuming..."; loadLiveFrame(); }
  else { clearTimeout(liveTimer); fpsInfo.textContent = "Paused by user"; }
}

function getOrigin(u){
  try { return new URL(u).origin.toLowerCase(); } catch(e){ return ""; }
}

function showMsg(id, text, kind){
  const el = document.getElementById(id);
  el.textContent = text;
  el.className = "status-msg show" + (kind ? " " + kind : "");
}

function toggleKeyVis(){
  const inp = document.getElementById("aiKey");
  const btn = document.getElementById("btnShowKey");
  if(inp.type === "password"){ inp.type = "text"; btn.textContent = "Hide"; }
  else { inp.type = "password"; btn.textContent = "Show"; }
}

function updateUrlPreview(){
  const mode = document.getElementById("aiMode").value;
  let base = document.getElementById("aiBaseUrl").value.trim().replace(/\/+$/, "");
  if(mode === "openai") base = base.replace(/\/chat\/completions$/, "");
  base = base.replace(/\/models$/, "").replace(/\/+$/, "");
  const model = document.getElementById("aiModel").value.trim().replace(/^models\//, "") || "<model>";
  const el = document.getElementById("urlPreview");
  if(!base){ el.textContent = "Enter provider Base URL (e.g. https://openrouter.ai/api/v1)"; }
  else if(mode === "gemini"){
    el.textContent = "Probe: GET " + base + "/models?pageSize=200  |  Scan: POST " + base + "/models/" + model + ":generateContent";
  } else {
    const extra = base.includes("openrouter.ai") && document.getElementById("chkVisOnly").checked
      ? "?input_modalities=image&output_modalities=text" : "";
    el.textContent = "Probe: GET " + base + "/models" + extra + "  |  Scan: POST " + base + "/chat/completions";
  }
  const sameHost = savedOrigin && getOrigin(base) === savedOrigin;
  const ks = document.getElementById("keyStatus");
  if(sameHost && savedHasKey){
    ks.textContent = "(Saved: " + savedKeyMask + " — leave blank to keep)";
  } else if(base.startsWith("http://")){
    ks.textContent = "(Optional for local HTTP server)";
  } else {
    ks.textContent = "(Enter API key for this provider)";
  }
}

function applyPreset(){
  const key = document.getElementById("aiPreset").value;
  const p = PRESETS[key];
  if(!p) return;
  document.getElementById("aiMode").value = p.mode;
  if(p.baseUrl) document.getElementById("aiBaseUrl").value = p.baseUrl;
  document.getElementById("aiNoThink").checked = p.noThink;
  document.getElementById("chkVisOnly").checked = p.vis;
  document.getElementById("aiClearKey").checked = false;
  if(p.model) document.getElementById("aiModel").value = p.model;
  probedModels = [];
  renderModelOptions();
  updateUrlPreview();
  showMsg("probeStatus", "Preset loaded. Enter API key if switching host, then click Probe Available Models.", "");
}

function pickModel(){
  const sel = document.getElementById("modelList");
  if(sel.value){
    document.getElementById("aiModel").value = sel.value;
    updateUrlPreview();
  }
}

function renderModelOptions(){
  const sel = document.getElementById("modelList");
  const q = document.getElementById("modelSearch").value.trim().toLowerCase();
  const visOnly = document.getElementById("chkVisOnly").checked;
  const freeOnly = document.getElementById("chkFreeOnly").checked;
  const current = document.getElementById("aiModel").value.trim();

  const items = probedModels.filter(m => {
    const low = m.id.toLowerCase();
    if(visOnly && !m.v) return false;
    if(freeOnly && !low.includes(":free")) return false;
    if(q && !low.includes(q)) return false;
    return true;
  });

  items.sort((a, b) => {
    const af = a.id.toLowerCase().includes(":free") ? 1 : 0;
    const bf = b.id.toLowerCase().includes(":free") ? 1 : 0;
    if(a.v !== b.v) return b.v - a.v;
    if(af !== bf) return bf - af;
    return a.id.localeCompare(b.id);
  });

  sel.innerHTML = "";
  if(items.length === 0){
    const opt = new Option(probedModels.length ? "(No models match filter — uncheck Vision likely)" : "(Click 'Probe Available Models' to discover)", "");
    opt.disabled = true;
    sel.add(opt);
  } else {
    for(const m of items){
      const tag = (m.v ? "[VIS] " : "[TXT] ") + m.id;
      const opt = new Option(tag, m.id);
      if(m.id === current) opt.selected = true;
      sel.add(opt);
    }
  }
  updateUrlPreview();
}

async function loadAiConfig(){
  try {
    const r = await fetch("/ai/config");
    const c = await r.json();
    document.getElementById("aiPreset").value = PRESETS[c.preset] ? c.preset : "custom";
    document.getElementById("aiMode").value = c.mode || "openai";
    document.getElementById("aiBaseUrl").value = c.baseUrl || "";
    document.getElementById("aiModel").value = c.model || "";
    document.getElementById("aiNoThink").checked = !!c.disableThinking;
    document.getElementById("aiMaxTok").value = c.maxTokens || 256;
    savedOrigin = getOrigin(c.baseUrl || "");
    savedHasKey = !!c.hasKey;
    savedKeyMask = c.keyMask || "(none)";
    document.getElementById("aiKey").value = "";
    document.getElementById("aiClearKey").checked = false;
    updateUrlPreview();
  } catch(e){
    showMsg("saveStatus", "Failed to load saved AI config: " + e, "err");
  }
}

async function probeModels(){
  const btn = document.getElementById("btnProbe");
  btn.disabled = true;
  btn.textContent = "Probing...";
  clearTimeout(liveTimer);
  showMsg("probeStatus", "Querying provider /models endpoint...", "");

  const body = new URLSearchParams({
    mode: document.getElementById("aiMode").value,
    baseUrl: document.getElementById("aiBaseUrl").value.trim(),
    apiKey: document.getElementById("aiKey").value.trim(),
    visionOnly: document.getElementById("chkVisOnly").checked ? "1" : "0"
  });

  try {
    const r = await fetch("/ai/probe", {
      method: "POST",
      headers: { "Content-Type": "application/x-www-form-urlencoded" },
      body
    });
    const d = await r.json();
    if(d.ok){
      probedModels = d.models || [];
      const visCount = probedModels.filter(m => m.v).length;
      if(visCount === 0 && probedModels.length > 0){
        document.getElementById("chkVisOnly").checked = false;
      }
      renderModelOptions();
      const extra = d.truncated ? " (capped at 200)" : "";
      showMsg("probeStatus", "OK: Found " + probedModels.length + "/" + d.total + " models (" + visCount + " vision-likely) in " + d.ms + " ms" + extra + ". Pick one below and click Save & Apply.", "ok");
    } else {
      showMsg("probeStatus", "Probe failed (HTTP " + (d.http ?? "?") + "): " + (d.error || "Unknown error"), "err");
    }
  } catch(e){
    showMsg("probeStatus", "Probe request failed: " + e, "err");
  } finally {
    btn.disabled = false;
    btn.textContent = "Probe Available Models";
    if(streamActive) scheduleNextFrame(600);
  }
}

async function saveAiConfig(){
  const btn = document.getElementById("btnSave");
  btn.disabled = true;
  const body = new URLSearchParams({
    preset: document.getElementById("aiPreset").value,
    mode: document.getElementById("aiMode").value,
    baseUrl: document.getElementById("aiBaseUrl").value.trim(),
    model: document.getElementById("aiModel").value.trim(),
    apiKey: document.getElementById("aiKey").value.trim(),
    clearKey: document.getElementById("aiClearKey").checked ? "1" : "0",
    disableThinking: document.getElementById("aiNoThink").checked ? "1" : "0",
    maxTokens: document.getElementById("aiMaxTok").value
  });

  try {
    const r = await fetch("/ai/save", {
      method: "POST",
      headers: { "Content-Type": "application/x-www-form-urlencoded" },
      body
    });
    const d = await r.json();
    if(d.ok){
      savedOrigin = getOrigin(d.baseUrl || "");
      savedHasKey = !!d.hasKey;
      savedKeyMask = d.keyMask || "(none)";
      document.getElementById("aiKey").value = "";
      document.getElementById("aiClearKey").checked = false;
      document.getElementById("aiModel").value = d.model || "";
      updateUrlPreview();
      showMsg("saveStatus", "Saved to ESP32 Flash: " + d.provider + " / " + d.model + " (Key: " + savedKeyMask + ")", "ok");
      pollState();
    } else {
      showMsg("saveStatus", "Save failed: " + (d.error || "Unknown error"), "err");
    }
  } catch(e){
    showMsg("saveStatus", "Save request failed: " + e, "err");
  } finally {
    btn.disabled = false;
  }
}

async function resetAiConfig(){
  try {
    const r = await fetch("/ai/reset", { method: "POST" });
    if(r.ok){
      await loadAiConfig();
      showMsg("saveStatus", "Reset to factory default (NVIDIA NIM).", "ok");
      pollState();
    }
  } catch(e){
    showMsg("saveStatus", "Reset failed: " + e, "err");
  }
}

async function triggerScan(){
  const b = document.getElementById("btnScan");
  b.disabled = true;
  b.textContent = "Scanning...";
  clearTimeout(liveTimer);
  try { await fetch("/trigger"); } catch(e){}
  setTimeout(() => { b.disabled = false; b.textContent = "Trigger AI Scan"; if(streamActive) scheduleNextFrame(800); }, 1500);
}

async function testSrv(lid){
  try { await fetch("/servo?lid=" + lid); } catch(e){}
}

async function pollState(){
  try {
    const [lr, sr] = await Promise.all([fetch("/logs"), fetch("/status")]);
    const logTxt = await lr.text();
    const el = document.getElementById("liveLog");
    const atBot = el.scrollTop + el.clientHeight >= el.scrollHeight - 20;
    el.textContent = logTxt;
    if(atBot) el.scrollTop = el.scrollHeight;

    const st = await sr.json();
    document.getElementById("sProv").textContent = st.provider || "-";
    document.getElementById("sModel").textContent = st.model || "-";
    document.getElementById("sCam").textContent = st.camReady ? "OK" : "ERR";
    document.getElementById("sSrv").textContent = st.servoReady ? "OK" : "ERR";
    const catEl = document.getElementById("sCat");
    catEl.textContent = st.category;
    catEl.className = "badge " + st.category;
    document.getElementById("sItemEn").textContent = st.itemEn;
    document.getElementById("sItemZh").textContent = st.itemZh;
    document.getElementById("sHttp").textContent = st.http;
    document.getElementById("sCnt").textContent = st.scanCount;
    document.getElementById("sLen").textContent = st.photoLen;
    document.getElementById("sDur").textContent = st.durationMs;
    document.getElementById("sHeap").textContent = st.freeHeap;
    document.getElementById("sReply").textContent = st.rawReply;
    if(st.scanCount !== lastSeenScan && st.photoLen > 0){
      lastSeenScan = st.scanCount;
      document.getElementById("lastImg").src = "/last.jpg?t=" + Date.now();
      document.getElementById("lastMeta").textContent = "Updated at Scan #" + st.scanCount;
    }
  } catch(e){}
}

loadAiConfig();
loadLiveFrame();
pollState();
setInterval(pollState, 1500);
</script>
</body>
</html>
)rawliteral";