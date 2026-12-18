#pragma once
#include <pgmspace.h>

namespace nodeweb {
const char kDashboardPage[] PROGMEM = R"DASH(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Tower Node</title>
<style>
:root{color-scheme:light;--bg:#eef2f4;--paper:#fff;--line:#dce4e7;--ink:#182731;--muted:#4d636d;--accent:#075c53;--warn:#9b4a14;--x:#087a70;--y:#ad571c;--z:#255a9c}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--ink);font:14px system-ui,sans-serif}
header{background:#172b35;color:#fff}
.head,main{max-width:1270px;margin:auto;padding:16px 24px}
.head{display:flex;justify-content:space-between;gap:15px;align-items:center;flex-wrap:wrap}
h1{font-size:clamp(22px,4vw,30px);margin:0}h2{font-size:17px;margin:0 0 12px}
.meta,.toolbar,.legend,.chartHead{display:flex;gap:8px 12px;align-items:center;flex-wrap:wrap}
.meta{color:#dbe8ea}.meta span{font-variant-numeric:tabular-nums}
#status{background:#314854;border-radius:5px;padding:4px 8px}
#state{color:#f8d0a7}#state.ready{color:#b6f2df}.muted,small,dt,th{color:var(--muted)}
.cards{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:10px}
section,.card,details{background:var(--paper);border:1px solid var(--line);border-radius:8px;min-width:0}
.card,section{padding:14px}.card strong{display:block;font-size:clamp(23px,4vw,38px);font-weight:650;line-height:1.2;margin:7px 0;white-space:nowrap}
.card small{display:block;line-height:1.4}.cards,section,.details{margin-bottom:12px}
strong,td,dd{font-variant-numeric:tabular-nums}
.controls .toolbar{align-self:end}
button,select,input[type=number]{border:1px solid #b9c8cd;border-radius:5px;background:#fff;color:var(--ink);font:inherit;padding:7px 9px;min-height:40px;min-width:0}
button{cursor:pointer;font-weight:600}select,input[type=number]{width:100%}
button.primary{background:var(--accent);color:white;border-color:var(--accent)}
button:disabled{opacity:.52;cursor:default}
:focus-visible{outline:2px solid #177a6f;outline-offset:2px}
#event,#plotState{min-height:19px;margin:8px 0 0}
.chartHead{justify-content:space-between}.chartHead h2{margin:0}.chartHead select{width:auto}
.legend label{cursor:pointer}.x{color:var(--x)}.y{color:var(--y)}.z{color:var(--z)}
canvas{width:100%;height:clamp(185px,29vw,340px);display:block}
#calibrate,#setBase{display:inline-flex;align-items:center;justify-content:center;gap:8px}
.spinner{width:14px;height:14px;border:2px solid var(--line);border-top-color:var(--accent);border-radius:50%;animation:spin .75s linear infinite}
button.primary .spinner{border-top-color:#91d8cf}
.spinner[hidden]{display:none}
@keyframes spin{to{transform:rotate(360deg)}}
@media(prefers-reduced-motion:reduce){.spinner{animation:none}}
progress{width:min(100%,320px);height:12px;accent-color:var(--accent)}
.baseline-values{margin:10px 0;display:grid;gap:10px;grid-template-columns:repeat(3,minmax(0,1fr))}
.baseline-values strong{display:block;margin-top:4px}
@media(max-width:480px){.head,main{padding:12px}.cards{grid-template-columns:repeat(2,minmax(0,1fr))}.card:last-child{grid-column:1/-1}.card,section{padding:10px}.controls button{flex:1 1 auto}.meta{font-size:13px}}
</style>
</head>
<body>
<header><div class="head">
  <div class="meta"><span id="status">Connecting</span><strong id="state">Waiting for data</strong></div>
</div></header>
<main>
<div class="cards" aria-label="Live measurements">
  <div class="card"><small>Roll X (°)</small><strong id="roll">—</strong></div>
  <div class="card"><small>Pitch Y (°)</small><strong id="pitch">—</strong></div>
  <div class="card"><small>Spatial Tilt Z (°)</small><strong id="spatialTilt">—</strong></div>
</div>
<section class="controls">
  <h2>Measurement controls</h2>
  <div class="toolbar">
    <button id="calibrate" type="button" data-action="calibrate" aria-busy="false" disabled>
      <span id="calibrateSpinner" class="spinner" aria-hidden="true" hidden></span><span id="calibrateLabel">Calibrate</span>
    </button>
    <button id="setBase" type="button" data-action="baseline" aria-busy="false" disabled>
      <span id="baselineSpinner" class="spinner" aria-hidden="true" hidden></span><span id="setBaseLabel">Set baseline</span>
    </button>
    <button id="clearCancel" type="button" data-action="reset" disabled>Clear</button>
  </div>
  <p id="event" role="status" class="muted"></p>
</section>
<section>
  <h2>Baseline</h2>
  <div class="baseline-values">
    <div><small>Baseline X (°)</small><strong id="baseX">—</strong></div>
    <div><small>Baseline Y (°)</small><strong id="baseY">—</strong></div>
    <div><small>Baseline Z (°)</small><strong id="baseZ">—</strong></div>
  </div>
  <p id="baselineState" role="status">Baseline unset</p>
  <div class="toolbar">
    <progress id="progress" max="1500" value="0" aria-label="Baseline capture progress"></progress>
    <span id="samples" class="muted">0 / 1500 valid samples</span>
  </div>
</section>
<section>
  <div class="chartHead"><h2>Live chart</h2>
    <div class="toolbar"><small>Window 60 s</small><button type="button" id="logging" aria-pressed="true">Pause chart</button>
      <button type="button" id="reset">Clear chart</button></div>
  </div>
  <div class="legend">
    <label class="x"><input type="checkbox" data-line="0" checked> Roll X</label>
    <label class="y"><input type="checkbox" data-line="1" checked> Pitch Y</label>
    <label class="z"><input type="checkbox" data-line="2" checked> Spatial Tilt Z</label>
  </div>
  <canvas id="chart" role="img" aria-label="Roll, pitch and spatial tilt in degrees over the last 60 seconds"></canvas>
</section>
</main>
<script>
const $ = id => document.getElementById(id);
const text = (id, value) => { $(id).textContent = value; };
const canvas = $('chart'), ctx = canvas.getContext('2d');
const capacity = 960, times = new Float64Array(capacity);
const values = new Float32Array(capacity * 3), links = new Uint32Array(capacity);
const visibility = [true,true,true], colors = ['#087a70','#ad571c','#255a9c'];
const decimals = 3, viewSeconds = 60;
const format = (value) => Number.isFinite(value) ? value.toFixed(decimals) : '—';
let cursor = 0, count = 0, lastSeq = null, lastUs = 0, transportEpoch = 0;
let logging = true, latest = null, pending = null;

function resetChart() { cursor = count = 0; lastSeq = null; draw(); }
function point(s) {
  times[cursor] = s.timeUs / 1e6;
  links[cursor] = transportEpoch;
  s.live.forEach((value,i) => { values[3*cursor+i] = Number.isFinite(value) ? value : NaN; });
  cursor = (cursor + 1) % capacity;
  count = Math.min(count + 1, capacity);
}
function draw() {
  const w = canvas.clientWidth, h = canvas.clientHeight, scale = Math.min(2,window.devicePixelRatio || 1);
  if (!w || !h) return;
  const bw = Math.round(w * scale), bh = Math.round(h * scale);
  if (canvas.width !== bw || canvas.height !== bh) { canvas.width = bw; canvas.height = bh; }
  ctx.setTransform(scale,0,0,scale,0,0); ctx.clearRect(0,0,w,h);
  const left = 60, right = w - 12, top = 12, bottom = h - 35;
  const first = (cursor - count + capacity) % capacity;
  const end = count ? times[(cursor - 1 + capacity) % capacity] : 0;
  const start = end - viewSeconds;
  let lo = Infinity, hi = -Infinity;
  for (let i = 0; i < count; i++) {
    const k = (first + i) % capacity;
    if (times[k] < start) continue;
    for (let axis = 0; axis < 3; axis++) {
      const v = values[3*k + axis];
      if (visibility[axis] && Number.isFinite(v)) { lo = Math.min(lo,v); hi = Math.max(hi,v); }
    }
  }
  if (!Number.isFinite(lo)) { lo = -0.1; hi = 0.1; }
  const pad = Math.max(0.005,(hi-lo)*0.12); lo -= pad; hi += pad;
  const px = t => left + (t-start)*(right-left)/viewSeconds;
  const py = v => bottom - (v-lo)*(bottom-top)/(hi-lo);
  ctx.font = '11px system-ui'; ctx.fillStyle = '#4d636d'; ctx.strokeStyle = '#dce4e7';
  for (let i = 0; i <= 4; i++) {
    const v = lo + (hi-lo)*i/4, y = py(v);
    ctx.fillText(v.toFixed(decimals)+'°',1,y+4);
    ctx.beginPath(); ctx.moveTo(left,y); ctx.lineTo(right,y); ctx.stroke();
    ctx.textAlign = i === 4 ? 'right' : 'left';
    ctx.fillText(String(-viewSeconds + viewSeconds*i/4),px(start+viewSeconds*i/4),bottom+15);
  }
  ctx.textAlign = 'center'; ctx.fillText('Seconds from most recent plotted frame',(left+right)/2,h-3);
  ctx.textAlign = 'left';
  for (let axis = 0; axis < 3; axis++) {
    if (!visibility[axis]) continue;
    ctx.strokeStyle = colors[axis]; ctx.fillStyle = colors[axis]; ctx.lineWidth = 1.6; ctx.beginPath();
    let previous = -1;
    for (let i = 0; i < count; i++) {
      const k = (first + i) % capacity, v = values[3*k+axis], t = times[k];
      if (t < start || !Number.isFinite(v)) { previous = -1; continue; }
      if (previous >= 0 && links[k] === links[previous] && Math.abs(v-values[3*previous+axis]) <= 180 &&
          t-times[previous] <= 0.5) ctx.lineTo(px(t),py(v));
      else { ctx.fillRect(px(t)-1,py(v)-1,2,2); ctx.moveTo(px(t),py(v)); }
      previous = k;
    }
    ctx.stroke(); ctx.lineWidth = 1;
  }
}

function buttons() {
  const s = latest?.fresh ? latest : null;
  const calibrating = Boolean(pending?.action === 'calibrate' || s?.calibrating);
  const capturing = Boolean(pending?.action === 'baseline' || s?.baseline.active);
  const clearing = pending?.action === 'reset' || s?.reset === 'clearing';
  const running = calibrating || capturing || pending?.action === 'cancel';
  $('calibrateSpinner').hidden = !calibrating;
  $('baselineSpinner').hidden = !capturing;
  text('calibrateLabel',calibrating ? 'Calibrating…' : 'Calibrate');
  text('setBaseLabel',capturing ? 'Setting baseline…' : 'Set baseline');
  $('calibrate').setAttribute('aria-busy',String(calibrating));
  $('setBase').setAttribute('aria-busy',String(capturing));
  $('calibrate').classList.toggle('primary',Boolean(s?.canCalibrate || calibrating));
  $('setBase').classList.toggle('primary',Boolean(capturing || s?.canBaseline));
  $('calibrate').disabled = Boolean(pending || calibrating || !s?.canCalibrate);
  $('setBase').disabled = Boolean(pending || capturing || !s?.canBaseline);
  const clearCancel = $('clearCancel');
  text('clearCancel', clearing ? 'Clearing…' : running ? 'Cancel' : 'Clear');
  clearCancel.dataset.action = running ? 'cancel' : 'reset';
  clearCancel.disabled = Boolean(pending || clearing || !(running ? s?.canCancel : s?.canReset));
}
function render(s) {
  latest = s;
  if (pending?.timer && s.fresh && s.controlRevision !== pending.revision) clearPending(pending);
  const b = s.baseline;
  const failed = !b.active && !b.confirmed && !['Idle','Complete','Cancelled'].includes(b.state);
  let state = 'Press Calibrate';
  if (!s.fresh) state = 'Measurement unavailable';
  else if (s.reset === 'clearing') state = 'Clearing calibration…';
  else if (s.reset === 'error') state = 'Clear failed · press Clear to retry';
  else if (!s.connected) state = 'MPU6050 unavailable · waiting for reconnect';
  else if (s.calibrating) state = 'Calibrating gyro';
  else if (b.active) state = b.state === 'Waiting for stability' ? 'Hold Node still' : b.state;
  else if (s.ready) state = 'Ready';
  else if (b.savedSamples && !b.confirmed) state = 'Saved baseline incompatible · press Clear';
  else if (failed && s.gyro) state = b.state + ' · press Set baseline to retry';
  else if (s.gyro) state = 'Press Set baseline';
  else if (s.reset === 'cleared') state = 'Calibration cleared · press Calibrate';
  else if (s.gyroSaveFailed) state = 'Calibration save failed · press Calibrate to retry';
  else if (s.calibrationTimedOut) state = 'Calibration timed out · press Calibrate to retry';
  else if (failed) state = b.state + ' · press Calibrate to retry';
  else if (b.state === 'Cancelled' || s.calibrationCancelled) state = 'Cancelled · press Calibrate';
  text('status', !s.fresh ? 'Data stale' : s.connected ? 'MPU6050 connected' : 'MPU6050 offline');
  text('state',state);
  $('state').classList.toggle('ready', Boolean(s.fresh && s.ready));
  const showLive = s.fresh && s.connected;
  const showBaseline = s.fresh && b.confirmed && !pending;
  ['roll','pitch','spatialTilt'].forEach((id,i) => text(id,format(showLive ? s.live[i] : null)));
  ['baseX','baseY','baseZ'].forEach((id,i) => text(id,format(showBaseline ? b.angles[i] : null)));
  text('baselineState', showBaseline ? 'Confirmed · ' + b.savedSamples + ' samples' :
    b.active ? b.state : b.savedSamples && !b.confirmed ? 'Saved baseline retained' : 'Baseline unset');
  const target = b.target || 1500;
  const collected = b.active || showBaseline ? Math.min(b.collected,target) : 0;
  $('progress').max = target;
  $('progress').value = collected;
  text('samples', collected + ' / ' + target + ' valid samples');
  if (s.fresh && s.timeUs < lastUs) resetChart();
  if (!showLive) transportEpoch++;
  if (showLive && logging && s.seq !== lastSeq) {
    lastSeq = s.seq; lastUs = s.timeUs; point(s); draw();
  }
  buttons();
}
function clearPending(action) {
  if (pending !== action) return;
  clearTimeout(action.timer);
  pending = null;
}
async function request(url, options) {
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(),1800);
  try {
    const response = await fetch(url,{...options,signal:controller.signal});
    const body = await response.json();
    return {ok:response.ok, body};
  } finally { clearTimeout(timeout); }
}
async function poll() {
  try {
    const response = await request('/api/snapshot', {cache:'no-store'});
    if (!response.ok) throw Error();
    render(response.body);
  } catch {
    const cached = latest;
    if (cached) render({...cached,fresh:false,connected:false});
    text('status','Connection lost');
    text('state','Waiting for Node connection');
  } finally { setTimeout(poll,125); }
}
async function command(action) {
  if (pending || !latest?.fresh) return;
  if (action === 'reset' && !window.confirm('Clear the saved gyro calibration and baseline?')) return;
  const requestState = {action, revision:latest.controlRevision, timer:0};
  pending = requestState;
  text('event','');
  render(latest);
  try {
    const response = await request('/api/control?action=' + action,
      {method:'POST',headers:{'X-Monitor-Control':'1'}});
    if (!response.ok) {
      clearPending(requestState);
      text('event',response.body.message);
    } else if (latest.fresh && latest.controlRevision !== requestState.revision) {
      clearPending(requestState);
    } else {
      requestState.timer = setTimeout(() => {
        clearPending(requestState);
        text('event','Node did not confirm the request. Check the connection and try again.');
        render(latest);
      },2000);
    }
  } catch {
    clearPending(requestState);
    text('event','Request failed. Check the connection and try again.');
  }
  render(latest);
}
document.querySelectorAll('[data-action]').forEach(b => {
  b.onclick = () => command(b.dataset.action);
});
$('logging').onclick = () => {
  logging = !logging;
  text('logging',logging ? 'Pause chart' : 'Resume chart');
  $('logging').setAttribute('aria-pressed',String(logging));
  if (logging) transportEpoch++;
};
$('reset').onclick = resetChart;
document.querySelectorAll('[data-line]').forEach(box => {
  box.onchange = () => { visibility[+box.dataset.line] = box.checked; draw(); };
});
window.addEventListener('resize',draw);
draw(); poll();
</script>
</body>
</html>)DASH";
} // namespace nodeweb
