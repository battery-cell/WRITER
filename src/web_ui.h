#pragma once

#include <pgmspace.h>

static const char WEB_UI_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>PenWriter</title>
<style>
  :root{--bg:#0f1419;--card:#1a222c;--b:#2c3948;--fg:#e8eef5;--mut:#93a4b8;--acc:#2589d8;--red:#d63b3b;}
  *{box-sizing:border-box}
  body{margin:0;padding:16px;background:var(--bg);color:var(--fg);font:14px/1.4 system-ui,sans-serif;max-width:560px;margin-inline:auto}
  header{display:flex;align-items:center;justify-content:space-between;gap:12px;margin-bottom:12px}
  h1{font-size:18px;margin:0}
  .card{background:var(--card);border:1px solid var(--b);border-radius:10px;padding:14px;margin-bottom:12px}
  h2{font-size:13px;text-transform:uppercase;letter-spacing:.05em;color:var(--mut);margin:0 0 10px}
  .row{display:flex;flex-wrap:wrap;gap:8px;align-items:center}
  label{display:flex;flex-direction:column;gap:4px;font-size:12px;color:var(--mut);flex:1;min-width:70px}
  input,textarea{background:#10161d;color:var(--fg);border:1px solid var(--b);border-radius:6px;padding:8px;font:inherit;width:100%}
  textarea{resize:vertical;min-height:58px}
  button{background:var(--acc);color:#fff;border:0;border-radius:6px;padding:9px 14px;font:inherit;font-weight:600;cursor:pointer}
  button.sec{background:#2d3b4c}
  button.stop{background:var(--red)}
  .stat{font-family:ui-monospace,monospace;font-size:13px;background:#10161d;border:1px solid var(--b);border-radius:6px;padding:8px 10px;white-space:pre-wrap}
</style>
</head>
<body>
<header>
  <h1>PenWriter (J1 / J2)</h1>
  <button class="stop" onclick="cmd('/stop')">STOP</button>
</header>

<div class="card">
  <div id="stat" class="stat">Connecting...</div>
</div>

<div class="card">
  <h2>Homing &amp; Motors</h2>
  <div class="row">
    <button onclick="cmd('/home')">Home All</button>
    <button class="sec" onclick="cmd('/home?axis=j1')">Home J1</button>
    <button class="sec" onclick="cmd('/home?axis=j2')">Home J2</button>
    <button class="sec" onclick="cmd('/zero?j1=-90&j2=0')">Zero (-90°, 0°)</button>
  </div>
  <div class="row" style="margin-top:8px">
    <button class="sec" onclick="cmd('/pen?down=0')">Pen Up</button>
    <button class="sec" onclick="cmd('/pen?down=1')">Pen Down</button>
    <button class="sec" onclick="cmd('/motors?en=1')">Enable</button>
    <button class="sec" onclick="cmd('/motors?en=0')">Disable</button>
  </div>
</div>

<div class="card">
  <h2>Write Text</h2>
  <textarea id="txt" placeholder="HELLO WORLD">HELLO</textarea>
  <div class="row" style="margin-top:8px">
    <label>X (mm)<input id="wx" type="number" step="1" value="-120"></label>
    <label>Y (mm)<input id="wy" type="number" step="1" value="-420"></label>
    <label>Height<input id="wh" type="number" step="1" value="25"></label>
    <label>Angle<input id="wa" type="number" step="1" value="0"></label>
  </div>
  <div class="row" style="margin-top:10px">
    <button onclick="writeText()">Write</button>
  </div>
</div>

<div class="card">
  <h2>Move XY</h2>
  <div class="row">
    <label>X (mm)<input id="mx" type="number" step="1" value="0"></label>
    <label>Y (mm)<input id="my" type="number" step="1" value="-420"></label>
  </div>
  <div class="row" style="margin-top:10px">
    <button class="sec" onclick="cmd('/move?draw=0&x='+v('mx')+'&y='+v('my'))">Travel (Pen Up)</button>
    <button onclick="cmd('/move?draw=1&x='+v('mx')+'&y='+v('my'))">Draw Line</button>
  </div>
</div>

<div class="card">
  <h2>Move Joints</h2>
  <div class="row">
    <label>J1 (-170..-19°)<input id="j1" type="number" step="1" value="-90"></label>
    <label>J2 (-145..+145°)<input id="j2" type="number" step="1" value="0"></label>
  </div>
  <div class="row" style="margin-top:10px">
    <button class="sec" onclick="cmd('/joints?j1='+v('j1')+'&j2='+v('j2'))">Move Joints</button>
    <button class="sec" onclick="cmd('/joints?j1=-90&j2=0')">Extend 180° (J2=0)</button>
  </div>
</div>

<script>
const v = id => encodeURIComponent(document.getElementById(id).value);
async function cmd(url) {
  try {
    const r = await fetch(url);
    const t = await r.text();
    if (!r.ok) alert(t);
  } catch (e) {
    console.error(e);
  }
  refresh();
}
function writeText() {
  const body = 'text=' + v('txt') + '&x=' + v('wx') + '&y=' + v('wy') +
               '&h=' + v('wh') + '&a=' + v('wa');
  fetch('/write', {
    method: 'POST',
    headers: {'Content-Type': 'application/x-www-form-urlencoded'},
    body
  }).then(async r => {
    const t = await r.text();
    if (!r.ok) alert(t);
    refresh();
  });
}
async function refresh() {
  try {
    const d = await (await fetch('/status')).json();
    document.getElementById('stat').textContent =
      `XY: (${d.x.toFixed(1)}, ${d.y.toFixed(1)}) mm  |  J1: ${d.j1.toFixed(1)}°  J2: ${d.j2.toFixed(1)}°\n` +
      `Pen: ${d.pen ? 'DOWN' : 'UP'}  |  Motors: ${d.enabled ? 'ON' : 'OFF'}  |  Homed: ${d.homed ? 'YES' : 'NO'}\n` +
      `Endstops: J1=${d.sw1 ? 'HIT' : 'open'}  J2=${d.sw2 ? 'HIT' : 'open'}  |  ${d.busy ? 'BUSY' : 'IDLE'}\n` +
      `Status: ${d.msg}`;
  } catch (_) {}
}
refresh();
setInterval(refresh, 500);
</script>
</body>
</html>
)rawliteral";
