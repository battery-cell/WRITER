#pragma once

#include <pgmspace.h>

static const char WEB_UI_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>PenWriter Control</title>
<style>
  :root{
    --bg:#0b1016;--card:#141c26;--card2:#1a2431;--b:#263445;--fg:#e8eef5;
    --mut:#8ea2b8;--acc:#2b90e8;--acc2:#1f6fb8;--ok:#2ecc71;--warn:#f1c40f;--red:#e04343;
  }
  *{box-sizing:border-box}
  body{margin:0;background:var(--bg);color:var(--fg);font:14px/1.45 system-ui,-apple-system,sans-serif;padding-bottom:28px}
  .topbar{position:sticky;top:0;z-index:20;background:rgba(11,16,22,.94);backdrop-filter:blur(8px);border-bottom:1px solid var(--b);padding:10px 14px;display:flex;align-items:center;justify-content:space-between;gap:10px}
  .brand{display:flex;align-items:center;gap:8px;min-width:0}
  .dot{width:10px;height:10px;border-radius:50%;background:var(--mut);flex-shrink:0}
  .dot.on{background:var(--ok);box-shadow:0 0 8px var(--ok)}
  .dot.busy{background:var(--warn);box-shadow:0 0 8px var(--warn)}
  .brand h1{font-size:16px;margin:0;white-space:nowrap}
  .badge{font-size:11px;color:var(--mut);background:var(--card2);border:1px solid var(--b);border-radius:999px;padding:2px 8px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
  .wrap{max-width:980px;margin:0 auto;padding:12px;display:grid;grid-template-columns:1.15fr 1fr;gap:12px}
  @media(max-width:820px){.wrap{grid-template-columns:1fr}}
  .card{background:var(--card);border:1px solid var(--b);border-radius:12px;padding:13px;margin-bottom:12px}
  .card:last-child{margin-bottom:0}
  h2{font-size:12px;text-transform:uppercase;letter-spacing:.06em;color:var(--mut);margin:0 0 10px;display:flex;align-items:center;justify-content:space-between}
  .row{display:flex;flex-wrap:wrap;gap:8px;align-items:center}
  .row-between{display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap}
  label.fld{display:flex;flex-direction:column;gap:4px;font-size:12px;color:var(--mut);flex:1;min-width:74px}
  label.chk{display:flex;align-items:center;gap:6px;font-size:13px;color:var(--fg);cursor:pointer;user-select:none}
  input[type=text],input[type=password],input[type=number],textarea,select{
    background:#0d131a;color:var(--fg);border:1px solid var(--b);border-radius:7px;padding:8px 9px;font:inherit;width:100%
  }
  input[type=checkbox]{width:16px;height:16px;accent-color:var(--acc)}
  textarea{resize:vertical;min-height:76px;font-family:ui-monospace,monospace}
  button{background:var(--acc);color:#fff;border:0;border-radius:7px;padding:9px 13px;font:inherit;font-weight:600;cursor:pointer;transition:background .15s,opacity .15s}
  button:hover{background:var(--acc2)}
  button:disabled{opacity:.45;cursor:not-allowed}
  button.sec{background:#253344;color:var(--fg)}
  button.sec:hover{background:#2f4055}
  button.ok{background:#239b56}
  button.ok:hover{background:#1e8449}
  button.stop{background:var(--red);padding:9px 18px;letter-spacing:.04em}
  button.stop:hover{background:#c03232}
  button.sm{padding:6px 10px;font-size:12px}
  .tabs{display:flex;gap:6px;margin-bottom:12px;background:var(--card);border:1px solid var(--b);border-radius:10px;padding:5px}
  .tab{flex:1;background:transparent;color:var(--mut);padding:8px 6px;border-radius:7px;font-size:13px}
  .tab.active{background:var(--acc);color:#fff}
  .pane{display:none}
  .pane.active{display:block}
  canvas{width:100%;height:auto;display:block;background:#0a0f15;border:1px solid var(--b);border-radius:9px;touch-action:none;cursor:crosshair}
  .statgrid{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-top:8px}
  @media(max-width:500px){.statgrid{grid-template-columns:repeat(2,1fr)}}
  .pill{background:#0e141c;border:1px solid var(--b);border-radius:8px;padding:6px 8px}
  .pill .k{font-size:10px;text-transform:uppercase;color:var(--mut)}
  .pill .v{font-family:ui-monospace,monospace;font-size:13px;font-weight:600}
  .progbar{height:6px;background:#0e141c;border-radius:999px;overflow:hidden;margin-top:8px;border:1px solid var(--b)}
  .progfill{height:100%;width:0%;background:linear-gradient(90deg,var(--acc),var(--ok));transition:width .2s}
  .msg{font-family:ui-monospace,monospace;font-size:12px;color:var(--mut);margin-top:6px;display:flex;justify-content:space-between;gap:8px}
  .jog{display:grid;grid-template-columns:repeat(3,54px);gap:6px;justify-content:center;margin:6px 0}
  .jog button{height:42px;padding:0}
  .netlist{display:flex;flex-direction:column;gap:6px;max-height:190px;overflow:auto;margin-top:8px}
  .netitem{display:flex;justify-content:space-between;align-items:center;background:#0e141c;border:1px solid var(--b);border-radius:7px;padding:7px 10px;cursor:pointer}
  .netitem:hover{border-color:var(--acc)}
  .hint{font-size:12px;color:var(--mut);margin:6px 0 0}
  .toast{position:fixed;bottom:14px;right:14px;background:#1d2b3a;border:1px solid var(--acc);color:#fff;padding:10px 14px;border-radius:9px;font-size:13px;z-index:50;display:none;max-width:340px;box-shadow:0 8px 24px rgba(0,0,0,.4)}
  .oktxt{color:var(--ok)} .warntxt{color:var(--warn)} .errtxt{color:var(--red)}
</style>
</head>
<body>

<div class="topbar">
  <div class="brand">
    <span id="connDot" class="dot"></span>
    <h1>PenWriter</h1>
    <span id="netBadge" class="badge">Connecting...</span>
  </div>
  <div class="row">
    <button class="sec sm" onclick="cmd('/home')" title="Home both axes">Home</button>
    <button class="stop" onclick="cmd('/stop')">STOP</button>
  </div>
</div>

<div class="wrap">
  <!-- LEFT: Live Whiteboard Canvas & Telemetry -->
  <div>
    <div class="card">
      <h2>
        <span>Whiteboard Preview &amp; Live Arm</span>
        <span id="canvasModeHint" style="font-weight:400;text-transform:none;color:var(--mut)">Drag text on board</span>
      </h2>
      <canvas id="board" width="600" height="400"></canvas>
      <div class="statgrid">
        <div class="pill"><div class="k">Pen XY (mm)</div><div id="sXY" class="v">--</div></div>
        <div class="pill"><div class="k">Joints J1 / J2</div><div id="sJ" class="v">--</div></div>
        <div class="pill"><div class="k">Pen / Motors</div><div id="sPM" class="v">--</div></div>
        <div class="pill"><div class="k">Homed / SW</div><div id="sHS" class="v">--</div></div>
      </div>
      <div class="progbar"><div id="progFill" class="progfill"></div></div>
      <div class="msg">
        <span id="sMsg">Connecting...</span>
        <span id="sProg"></span>
      </div>
    </div>
  </div>

  <!-- RIGHT: Tabbed Controls -->
  <div>
    <div class="tabs">
      <button class="tab active" data-tab="write" onclick="setTab('write')">Write</button>
      <button class="tab" data-tab="draw" onclick="setTab('draw')">Draw</button>
      <button class="tab" data-tab="ctrl" onclick="setTab('ctrl')">Control</button>
      <button class="tab" data-tab="cfg" onclick="setTab('cfg')">Settings &amp; Wi-Fi</button>
    </div>

    <!-- TAB: WRITE -->
    <div id="pane-write" class="pane active">
      <div class="card">
        <h2>
          <span>Automatic Text Writer</span>
          <span id="reachTag" class="oktxt" style="font-size:11px;text-transform:none">Reachable</span>
        </h2>
        <textarea id="txt" placeholder="Type text to write on the whiteboard..." oninput="onTextInput()">Hello World!</textarea>
        <div class="row" style="margin-top:8px">
          <label class="fld">X (mm)<input id="wx" type="number" step="5" value="-130" oninput="drawBoard()"></label>
          <label class="fld">Y (mm)<input id="wy" type="number" step="5" value="-410" oninput="drawBoard()"></label>
          <label class="fld">Height (mm)<input id="wh" type="number" step="1" min="6" max="120" value="28" oninput="drawBoard()"></label>
          <label class="fld">Angle (°)<input id="wa" type="number" step="5" min="-90" max="90" value="0" oninput="drawBoard()"></label>
        </div>
        <div class="row" style="margin-top:10px">
          <button class="sec sm" onclick="autoCenterText()">Auto-Center</button>
          <button class="sec sm" onclick="autoWrapText()">Auto-Wrap</button>
          <button class="sec sm" onclick="document.getElementById('txt').value='';drawBoard()">Clear</button>
        </div>
        <div class="row" style="margin-top:10px">
          <label class="chk"><input id="wAutoHome" type="checkbox" checked> Auto-home if needed</label>
          <label class="chk"><input id="wPark" type="checkbox"> Park arm when done</label>
        </div>
        <div class="row" style="margin-top:12px">
          <button class="ok" style="flex:1" onclick="sendWrite()">Write on Whiteboard</button>
        </div>
        <p class="hint">Tip: Drag directly on the whiteboard canvas to reposition text. Green = reachable, Red = outside workspace.</p>
      </div>
    </div>

    <!-- TAB: DRAW -->
    <div id="pane-draw" class="pane">
      <div class="card">
        <h2>
          <span>Freehand Whiteboard Sketch</span>
          <span id="drawInfo" style="font-size:11px;text-transform:none;color:var(--mut)">0 strokes</span>
        </h2>
        <p class="hint" style="margin-top:0;margin-bottom:10px">Draw with your mouse or finger directly inside the green reachable area on the canvas.</p>
        <div class="row">
          <button class="sec sm" onclick="undoStroke()">Undo Stroke</button>
          <button class="sec sm" onclick="clearSketch()">Clear Sketch</button>
          <button class="sec sm" onclick="addTestBox()">Add Test Box</button>
        </div>
        <div class="row" style="margin-top:10px">
          <label class="chk"><input id="dAutoHome" type="checkbox" checked> Auto-home if needed</label>
          <label class="chk"><input id="dPark" type="checkbox"> Park arm when done</label>
        </div>
        <div class="row" style="margin-top:12px">
          <button class="ok" style="flex:1" onclick="sendSketch()">Draw Sketch on Board</button>
        </div>
      </div>
    </div>

    <!-- TAB: CONTROL -->
    <div id="pane-ctrl" class="pane">
      <div class="card">
        <h2>Homing, Pen &amp; Motors</h2>
        <div class="row">
          <button onclick="cmd('/home')">Home All</button>
          <button class="sec" onclick="cmd('/home?axis=j1')">Home J1</button>
          <button class="sec" onclick="cmd('/home?axis=j2')">Home J2</button>
          <button class="sec" onclick="cmd('/park')">Park</button>
        </div>
        <div class="row" style="margin-top:8px">
          <button class="sec" onclick="cmd('/pen?down=0')">Pen Up</button>
          <button class="sec" onclick="cmd('/pen?down=1')">Pen Down</button>
          <button class="sec" onclick="cmd('/motors?en=1')">Enable</button>
          <button class="sec" onclick="cmd('/motors?en=0')">Disable</button>
          <button class="sec sm" onclick="cmd('/zero?j1=-90&j2=0')">Zero (-90°,0°)</button>
        </div>
      </div>

      <div class="card">
        <h2>
          <span>Jog XY</span>
          <select id="jogStep" style="width:auto;padding:4px 8px;font-size:12px">
            <option value="5">5 mm</option>
            <option value="20" selected>20 mm</option>
            <option value="50">50 mm</option>
          </select>
        </h2>
        <div class="jog">
          <div></div><button class="sec" onclick="jog(0,1)">+Y</button><div></div>
          <button class="sec" onclick="jog(-1,0)">-X</button>
          <button class="sec" onclick="cmd('/move?draw=0&x=0&y=-420')" title="Center">●</button>
          <button class="sec" onclick="jog(1,0)">+X</button>
          <div></div><button class="sec" onclick="jog(0,-1)">-Y</button><div></div>
        </div>
      </div>

      <div class="card">
        <h2>Move XY / Joints</h2>
        <div class="row">
          <label class="fld">X (mm)<input id="mx" type="number" step="1" value="0"></label>
          <label class="fld">Y (mm)<input id="my" type="number" step="1" value="-420"></label>
        </div>
        <div class="row" style="margin-top:8px">
          <button class="sec" onclick="cmd('/move?draw=0&x='+v('mx')+'&y='+v('my'))">Travel (Pen Up)</button>
          <button onclick="cmd('/move?draw=1&x='+v('mx')+'&y='+v('my'))">Draw Line</button>
        </div>
        <div class="row" style="margin-top:12px">
          <label class="fld"><span id="j1Lbl">J1 (-170..-19°)</span><input id="j1" type="number" step="1" value="-90"></label>
          <label class="fld"><span id="j2Lbl">J2 (-145..+145°)</span><input id="j2" type="number" step="1" value="0"></label>
        </div>
        <div class="row" style="margin-top:8px">
          <button class="sec" onclick="cmd('/joints?j1='+v('j1')+'&j2='+v('j2'))">Move Joints</button>
          <button class="sec" onclick="cmd('/joints?j1=-90&j2=0')">Extend 180°</button>
        </div>
      </div>
    </div>

    <!-- TAB: SETTINGS & WIFI -->
    <div id="pane-cfg" class="pane">
      <div class="card">
        <h2>Pen Servo &amp; Speed Calibration (Saved to Flash)</h2>
        <div class="row">
          <label class="fld">Pen Up (µs)<input id="cPenUp" type="number" min="500" max="2500" step="10" value="1000"></label>
          <button class="sec sm" style="margin-top:16px" onclick="cmd('/pen_test?us='+v('cPenUp'))">Test Up</button>
        </div>
        <div class="row" style="margin-top:8px">
          <label class="fld">Pen Down (µs)<input id="cPenDown" type="number" min="500" max="2500" step="10" value="1750"></label>
          <button class="sec sm" style="margin-top:16px" onclick="cmd('/pen_test?us='+v('cPenDown'))">Test Down</button>
        </div>
        <div class="row" style="margin-top:8px">
          <label class="fld">Settle (ms)<input id="cSettle" type="number" min="20" max="1500" step="10" value="180"></label>
          <label class="fld">Draw (mm/s)<input id="cDrawSpd" type="number" min="5" max="150" step="1" value="45"></label>
          <label class="fld">Travel (°/s)<input id="cTravSpd" type="number" min="10" max="180" step="5" value="60"></label>
        </div>
        <div class="row" style="margin-top:10px">
          <button class="ok" onclick="saveConfig()">Save Calibration</button>
        </div>
      </div>

      <div class="card">
        <h2>Arm Geometry &amp; Drive (Saved to Flash)</h2>
        <div class="row">
          <label class="fld">Upper Arm L1 (mm)<input id="cL1" type="number" min="50" max="1000" step="0.5" value="325"></label>
          <label class="fld">Forearm L2 (mm)<input id="cL2" type="number" min="50" max="1000" step="0.5" value="310"></label>
        </div>
        <div class="row" style="margin-top:8px">
          <label class="fld">J1 Min (°)<input id="cJ1Min" type="number" min="-180" max="180" step="1" value="-170"></label>
          <label class="fld">J1 Max (°)<input id="cJ1Max" type="number" min="-180" max="180" step="1" value="-19"></label>
          <label class="fld">J1 Home (°)<input id="cJ1Home" type="number" min="-180" max="180" step="1" value="-19"></label>
        </div>
        <div class="row" style="margin-top:8px">
          <label class="fld">J2 Min (°)<input id="cJ2Min" type="number" min="-180" max="180" step="1" value="-145"></label>
          <label class="fld">J2 Max (°)<input id="cJ2Max" type="number" min="-180" max="180" step="1" value="145"></label>
          <label class="fld">J2 Home (°)<input id="cJ2Home" type="number" min="-180" max="180" step="1" value="-145"></label>
        </div>
        <div class="row" style="margin-top:8px">
          <label class="fld">M1 Pinion (T)<input id="cM1T" type="number" min="8" max="60" step="1" value="19"></label>
          <label class="fld">M2 Pinion (T)<input id="cM2T" type="number" min="8" max="60" step="1" value="19"></label>
          <label class="fld">Microsteps<select id="cMs"><option value="1">1 (Full)</option><option value="2">2</option><option value="4">4</option><option value="8">8</option><option value="16" selected>16</option><option value="32">32</option></select></label>
        </div>
        <div class="row" style="margin-top:8px">
          <label class="chk"><input id="cM1Inv" type="checkbox" checked> Invert M1 DIR</label>
          <label class="chk"><input id="cM2Inv" type="checkbox" checked> Invert M2 DIR</label>
        </div>
        <div class="row" style="margin-top:10px">
          <button class="ok" onclick="saveConfig()">Save Geometry &amp; Drive</button>
          <button class="sec sm" onclick="resetGeomDefaults()">Defaults</button>
        </div>
        <p class="hint">Link lengths L1/L2, joint limits, home angles, pinion teeth (against 60T/48T), and microstepping update IK and the live reach map immediately.</p>
      </div>

      <div class="card">
        <h2>Wi-Fi Setup</h2>
        <div id="wifiInfo" class="hint" style="margin-top:0;margin-bottom:8px">Loading Wi-Fi info...</div>
        <div class="row">
          <button class="sec sm" onclick="scanWiFi()">Scan Nearby Wi-Fi</button>
          <button class="sec sm" onclick="forgetWiFi()">Reset to AP Mode</button>
        </div>
        <div id="netList" class="netlist"></div>
        <div class="row" style="margin-top:10px">
          <label class="fld">Wi-Fi SSID<input id="wifiSsid" type="text" placeholder="Your Wi-Fi network name"></label>
          <label class="fld">Password<input id="wifiPass" type="password" placeholder="Wi-Fi password"></label>
        </div>
        <div class="row" style="margin-top:10px">
          <button onclick="saveWiFi()">Save &amp; Connect</button>
        </div>
        <p class="hint">After saving, the ESP32 reboots and connects to your Wi-Fi. Access it at <b>http://penwriter.local</b> or its router IP. If connection fails, it automatically falls back to AP <b>PenWriter</b>.</p>
      </div>
    </div>
  </div>
</div>

<div id="toast" class="toast"></div>

<script>
const $ = id => document.getElementById(id);
const v = id => encodeURIComponent($(id).value);

// Machine geometry (updated from /config)
const G = { l1:325, l2:310, j1Min:-170, j1Max:-19, j2Min:-145, j2Max:145 };
// Live state
const S = { x:0, y:-635, j1:-90, j2:0, pen:0, enabled:1, homed:0, sw1:0, sw2:0, busy:0, progDone:0, progTotal:0 };

let currentTab = 'write';
let sketchPaths = [];
let activeStroke = null;
let draggingText = false;
let dragOffset = {x:0, y:0};

// Compact stroke font preview (matches firmware 4x6 grid, CHAR_ADVANCE=5.2, LINE_ADVANCE=8.5)
const CHAR_ADV = 5.2, LINE_ADV = 8.5, GRID_H = 6.0;
const FONT = {
  A:[[0,0,2,6,4,0],[1,2,3,2]], B:[[0,0,0,6,3,6,4,5,4,4,3,3,0,3],[3,3,4,2,4,1,3,0,0,0]],
  C:[[4,5,3,6,1,6,0,5,0,1,1,0,3,0,4,1]], D:[[0,0,0,6,3,6,4,5,4,1,3,0,0,0]],
  E:[[4,6,0,6,0,0,4,0],[0,3,3,3]], F:[[0,0,0,6,4,6],[0,3,3,3]],
  G:[[4,5,3,6,1,6,0,5,0,1,1,0,3,0,4,1,4,3,2,3]], H:[[0,0,0,6],[4,6,4,0],[0,3,4,3]],
  I:[[1,6,3,6],[2,6,2,0],[1,0,3,0]], J:[[1,6,4,6],[3,6,3,1,2,0,1,0,0,1]],
  K:[[0,0,0,6],[4,6,0,3,4,0]], L:[[0,6,0,0,4,0]], M:[[0,0,0,6,2,3,4,6,4,0]],
  N:[[0,0,0,6,4,0,4,6]], O:[[1,0,0,1,0,5,1,6,3,6,4,5,4,1,3,0,1,0]],
  P:[[0,0,0,6,3,6,4,5,4,4,3,3,0,3]], Q:[[1,0,0,1,0,5,1,6,3,6,4,5,4,1,3,0,1,0],[2,2,4,0]],
  R:[[0,0,0,6,3,6,4,5,4,4,3,3,0,3],[2,3,4,0]], S:[[4,5,3,6,1,6,0,5,0,4,1,3,3,3,4,2,4,1,3,0,1,0,0,1]],
  T:[[0,6,4,6],[2,6,2,0]], U:[[0,6,0,1,1,0,3,0,4,1,4,6]], V:[[0,6,2,0,4,6]],
  W:[[0,6,1,0,2,3,3,0,4,6]], X:[[0,6,4,0],[4,6,0,0]], Y:[[0,6,2,3,4,6],[2,3,2,0]],
  Z:[[0,6,4,6,0,0,4,0]],
  a:[[1,4,3,4,4,3,4,0],[4,2,1,2,0,1,1,0,3,0,4,1]], b:[[0,6,0,0,3,0,4,1,4,3,3,4,0,4]],
  c:[[4,3,3,4,1,4,0,3,0,1,1,0,3,0,4,1]], d:[[4,6,4,0,1,0,0,1,0,3,1,4,4,4]],
  e:[[0,2,4,2,4,3,3,4,1,4,0,3,0,1,1,0,3,0,4,1]], f:[[4,5,3,6,2,6,1,5,1,0],[0,4,3,4]],
  g:[[4,4,1,4,0,3,1,2,4,2],[4,4,4,1,3,0,1,0,0,1]], h:[[0,6,0,0],[0,3,1,4,3,4,4,3,4,0]],
  i:[[2,4,2,0],[2,6,2,5]], j:[[3,4,3,1,2,0,1,0,0,1],[3,6,3,5]], k:[[0,6,0,0],[4,4,0,2,4,0]],
  l:[[1,6,2,6,2,1,3,0]], m:[[0,4,0,0],[0,3,1,4,2,3,2,0],[2,3,3,4,4,3,4,0]],
  n:[[0,4,0,0],[0,3,1,4,3,4,4,3,4,0]], o:[[1,4,3,4,4,3,4,1,3,0,1,0,0,1,0,3,1,4]],
  p:[[0,0,0,5,3,5,4,4,4,3,3,2,0,2]], q:[[4,0,4,5,1,5,0,4,0,3,1,2,4,2]],
  r:[[1,4,1,0],[1,3,2,4,4,4]], s:[[4,3,3,4,1,4,0,3,1,2,3,2,4,1,3,0,1,0,0,1]],
  t:[[2,6,2,1,3,0,4,0],[1,4,4,4]], u:[[0,4,0,1,1,0,3,0,4,1,4,4],[4,1,4,0]],
  v:[[0,4,2,0,4,4]], w:[[0,4,1,0,2,2,3,0,4,4]], x:[[0,4,4,0],[4,4,0,0]],
  y:[[0,4,2,2,4,4],[2,2,1,0,0,0]], z:[[0,4,4,4,0,0,4,0]],
  '0':[[1,0,0,1,0,5,1,6,3,6,4,5,4,1,3,0,1,0],[0,1,4,5]], '1':[[1,5,2,6,2,0],[1,0,3,0]],
  '2':[[0,5,1,6,3,6,4,5,4,4,0,0,4,0]], '3':[[0,5,1,6,3,6,4,5,4,4,3,3,2,3],[3,3,4,2,4,1,3,0,1,0,0,1]],
  '4':[[3,0,3,6,0,2,4,2]], '5':[[4,6,0,6,0,3,3,3,4,2,4,1,3,0,1,0,0,1]],
  '6':[[3,6,1,6,0,5,0,1,1,0,3,0,4,1,4,2,3,3,0,3]], '7':[[0,6,4,6,1,0]],
  '8':[[1,3,0,4,0,5,1,6,3,6,4,5,4,4,3,3,1,3,0,2,0,1,1,0,3,0,4,1,4,2,3,3]],
  '9':[[4,3,1,3,0,4,0,5,1,6,3,6,4,5,4,1,3,0,1,0]],
  '.':[[2,0,2,1]], ',':[[2,1,1,0]], '!':[[2,6,2,2],[2,1,2,0]], '?':[[0,5,1,6,3,6,4,5,4,4,2,3,2,2],[2,1,2,0]],
  '-':[[1,3,3,3]], '+':[[2,1,2,5],[0,3,4,3]], ':':[[2,4,2,5],[2,1,2,2]], ';':[[2,4,2,5],[2,1,1,0]],
  '/':[[0,0,4,6]], '(':[[3,6,1,4,1,2,3,0]], ')':[[1,6,3,4,3,2,1,0]], '[':[[3,6,1,6,1,0,3,0]], ']':[[1,6,3,6,3,0,1,0]],
  '_':[[0,0,4,0]], '=':[[0,4,4,4],[0,2,4,2]], "'":[[2,6,2,4]], '"':[[1,6,1,4],[3,6,3,4]],
  '*':[[2,1,2,5],[0,2,4,4],[0,4,4,2]], '<':[[3,5,1,3,3,1]], '>':[[1,5,3,3,1,1]],
  '#':[[1,6,1,0],[3,6,3,0],[0,4,4,4],[0,2,4,2]], '%':[[0,0,4,6],[0,5,1,6,1,5,0,5],[3,1,4,1,4,0,3,0,3,1]],
  '@':[[3,2,2,2,1,3,2,4,3,4,3,2,4,2,4,5,3,6,1,6,0,5,0,1,1,0,4,0]], '&':[[4,0,0,4,0,5,1,6,2,6,3,5,0,2,0,1,1,0,2,0,4,2]]
};

function toast(msg, isErr) {
  const el = $('toast');
  el.textContent = msg;
  el.style.borderColor = isErr ? 'var(--red)' : 'var(--acc)';
  el.style.display = 'block';
  clearTimeout(toast._t);
  toast._t = setTimeout(() => el.style.display = 'none', 3200);
}

function setTab(name) {
  currentTab = name;
  document.querySelectorAll('.tab').forEach(b => b.classList.toggle('active', b.dataset.tab === name));
  document.querySelectorAll('.pane').forEach(p => p.classList.toggle('active', p.id === 'pane-' + name));
  $('canvasModeHint').textContent =
    name === 'draw' ? 'Draw strokes on board' :
    name === 'write' ? 'Drag text on board' : 'Click board to set Move XY';
  drawBoard();
}

// Inverse kinematics check matching firmware kinematics.h
function wrapDeg(d) { d = d % 360; if (d <= -180) d += 360; if (d > 180) d -= 360; return d; }
function inLimits(j1, j2) { return j1 >= G.j1Min - 1e-3 && j1 <= G.j1Max + 1e-3 && j2 >= G.j2Min - 1e-3 && j2 <= G.j2Max + 1e-3; }
function isReachable(x, y) {
  const r2 = x*x + y*y;
  if (r2 < 1e-4) return false;
  let c2 = (r2 - G.l1*G.l1 - G.l2*G.l2) / (2 * G.l1 * G.l2);
  if (c2 < -1.0001 || c2 > 1.0001) return false;
  c2 = Math.max(-1, Math.min(1, c2));
  const absB = Math.acos(c2), phi = Math.atan2(y, x);
  for (const sgn of [-1, 1]) {
    const b = sgn * absB;
    const a = phi - Math.atan2(G.l2 * Math.sin(b), G.l1 + G.l2 * Math.cos(b));
    if (inLimits(wrapDeg(a * 180 / Math.PI), wrapDeg(b * 180 / Math.PI))) return true;
  }
  return false;
}

// World (mm) <-> Canvas (px): X in [-660..+660], Y in [-670..+110]
const VIEW = { xMin:-660, xMax:660, yMin:-670, yMax:120 };
const cvs = $('board');
const ctx = cvs.getContext('2d');

function w2c(x, y) {
  return [
    (x - VIEW.xMin) / (VIEW.xMax - VIEW.xMin) * cvs.width,
    (VIEW.yMax - y) / (VIEW.yMax - VIEW.yMin) * cvs.height
  ];
}
function c2w(px, py) {
  const r = cvs.getBoundingClientRect();
  const nx = (px - r.left) / r.width;
  const ny = (py - r.top) / r.height;
  return {
    x: VIEW.xMin + nx * (VIEW.xMax - VIEW.xMin),
    y: VIEW.yMax - ny * (VIEW.yMax - VIEW.yMin)
  };
}

// Precompute workspace mask on offscreen canvas for fast redraw
let wsCanvas = null;
function buildWorkspaceCache() {
  wsCanvas = document.createElement('canvas');
  wsCanvas.width = cvs.width;
  wsCanvas.height = cvs.height;
  const wctx = wsCanvas.getContext('2d');
  const step = 4;
  wctx.fillStyle = 'rgba(43, 144, 232, 0.14)';
  for (let py = 0; py < cvs.height; py += step) {
    for (let px = 0; px < cvs.width; px += step) {
      const wx = VIEW.xMin + (px / cvs.width) * (VIEW.xMax - VIEW.xMin);
      const wy = VIEW.yMax - (py / cvs.height) * (VIEW.yMax - VIEW.yMin);
      if (isReachable(wx, wy)) wctx.fillRect(px, py, step, step);
    }
  }
}

function getTextStrokes() {
  const txt = $('txt').value;
  const sx = parseFloat($('wx').value) || 0;
  const sy = parseFloat($('wy').value) || -410;
  const h  = Math.max(2, parseFloat($('wh').value) || 25);
  const ang = (parseFloat($('wa').value) || 0) * Math.PI / 180;
  const scale = h / GRID_H, ca = Math.cos(ang), sa = Math.sin(ang);
  const toW = (lx, ly) => ({ x: sx + (lx*ca - ly*sa)*scale, y: sy + (lx*sa + ly*ca)*scale });

  let cx = 0, cy = 0, allOk = true;
  const strokes = [];
  for (let idx = 0; idx < txt.length; idx++) {
    const ch = txt[idx];
    if (ch === '\r') continue;
    if (ch === '\n') { cx = 0; cy -= LINE_ADV; continue; }
    if (ch === ' ' || ch === '\t') { cx += CHAR_ADV; continue; }
    const g = FONT[ch];
    if (!g) { cx += CHAR_ADV; continue; }
    for (const seg of g) {
      const pts = [];
      let segOk = true;
      for (let i = 0; i < seg.length; i += 2) {
        const pt = toW(cx + seg[i], cy + seg[i+1]);
        if (!isReachable(pt.x, pt.y)) { segOk = false; allOk = false; }
        pts.push(pt);
      }
      strokes.push({ pts, ok: segOk });
    }
    cx += CHAR_ADV;
  }
  return { strokes, allOk };
}

function drawBoard() {
  if (!wsCanvas) buildWorkspaceCache();
  ctx.clearRect(0, 0, cvs.width, cvs.height);
  ctx.drawImage(wsCanvas, 0, 0);

  // Millimeter grid (every 100mm)
  ctx.strokeStyle = 'rgba(255,255,255,0.06)';
  ctx.lineWidth = 1;
  for (let x = -600; x <= 600; x += 100) {
    const [px] = w2c(x, 0);
    ctx.beginPath(); ctx.moveTo(px, 0); ctx.lineTo(px, cvs.height); ctx.stroke();
  }
  for (let y = -600; y <= 100; y += 100) {
    const [, py] = w2c(0, y);
    ctx.beginPath(); ctx.moveTo(0, py); ctx.lineTo(cvs.width, py); ctx.stroke();
  }

  // Axis lines at X=0 and Y=0
  const [ox, oy] = w2c(0, 0);
  ctx.strokeStyle = 'rgba(255,255,255,0.16)';
  ctx.beginPath(); ctx.moveTo(ox, 0); ctx.lineTo(ox, cvs.height); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(0, oy); ctx.lineTo(cvs.width, oy); ctx.stroke();

  // Sweet-spot writing guide rectangle (-280..+280, -520..-280)
  const [rx1, ry1] = w2c(-280, -280);
  const [rx2, ry2] = w2c(280, -520);
  ctx.strokeStyle = 'rgba(46,204,113,0.22)';
  ctx.setLineDash([4, 4]);
  ctx.strokeRect(rx1, ry1, rx2 - rx1, ry2 - ry1);
  ctx.setLineDash([]);

  // Render text preview
  if (currentTab === 'write' || sketchPaths.length === 0) {
    const { strokes, allOk } = getTextStrokes();
    const tag = $('reachTag');
    if (tag) {
      tag.textContent = allOk ? 'All strokes reachable' : 'Some strokes OUT OF REACH';
      tag.className = allOk ? 'oktxt' : 'errtxt';
    }
    ctx.lineWidth = 2;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    for (const st of strokes) {
      ctx.strokeStyle = st.ok ? '#2ecc71' : '#e04343';
      ctx.beginPath();
      st.pts.forEach((p, i) => {
        const [cx, cy] = w2c(p.x, p.y);
        if (i === 0) ctx.moveTo(cx, cy); else ctx.lineTo(cx, cy);
      });
      ctx.stroke();
    }
    // Text anchor crosshair
    const [ax, ay] = w2c(parseFloat($('wx').value)||0, parseFloat($('wy').value)||-410);
    ctx.fillStyle = '#f1c40f';
    ctx.beginPath(); ctx.arc(ax, ay, 4, 0, Math.PI*2); ctx.fill();
  }

  // Render freehand sketch paths
  if (sketchPaths.length > 0) {
    ctx.lineWidth = 2.2;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    for (const poly of sketchPaths) {
      let ok = poly.every(p => isReachable(p.x, p.y));
      ctx.strokeStyle = ok ? '#38bdf8' : '#e04343';
      ctx.beginPath();
      poly.forEach((p, i) => {
        const [cx, cy] = w2c(p.x, p.y);
        if (i === 0) ctx.moveTo(cx, cy); else ctx.lineTo(cx, cy);
      });
      if (poly.length === 1) {
        const [cx, cy] = w2c(poly[0].x, poly[0].y);
        ctx.arc(cx, cy, 2, 0, Math.PI*2);
      }
      ctx.stroke();
    }
  }

  // Draw live 2-link SCARA arm
  const a1 = S.j1 * Math.PI / 180;
  const a12 = (S.j1 + S.j2) * Math.PI / 180;
  const ex = G.l1 * Math.cos(a1), ey = G.l1 * Math.sin(a1);
  const px = ex + G.l2 * Math.cos(a12), py = ey + G.l2 * Math.sin(a12);
  const [b0x, b0y] = w2c(0, 0);
  const [e0x, e0y] = w2c(ex, ey);
  const [p0x, p0y] = w2c(px, py);

  ctx.lineCap = 'round';
  ctx.strokeStyle = '#94a3b8'; ctx.lineWidth = 5;
  ctx.beginPath(); ctx.moveTo(b0x, b0y); ctx.lineTo(e0x, e0y); ctx.stroke();
  ctx.strokeStyle = '#cbd5e1'; ctx.lineWidth = 4;
  ctx.beginPath(); ctx.moveTo(e0x, e0y); ctx.lineTo(p0x, p0y); ctx.stroke();

  // Shoulder & Elbow joints
  ctx.fillStyle = '#e8eef5';
  ctx.beginPath(); ctx.arc(b0x, b0y, 6, 0, Math.PI*2); ctx.fill();
  ctx.fillStyle = '#2b90e8';
  ctx.beginPath(); ctx.arc(e0x, e0y, 5, 0, Math.PI*2); ctx.fill();

  // Pen tip
  ctx.fillStyle = S.pen ? '#2ecc71' : '#f1c40f';
  ctx.beginPath(); ctx.arc(p0x, p0y, S.pen ? 6 : 4.5, 0, Math.PI*2); ctx.fill();
  ctx.strokeStyle = '#0b1016'; ctx.lineWidth = 1.5; ctx.stroke();
}

// Canvas pointer interaction (drag text / freehand draw / set Move XY)
cvs.addEventListener('pointerdown', e => {
  cvs.setPointerCapture(e.pointerId);
  const pt = c2w(e.clientX, e.clientY);
  if (currentTab === 'draw') {
    if (!isReachable(pt.x, pt.y)) { toast('Start point is outside reachable zone', true); return; }
    activeStroke = [pt];
    sketchPaths.push(activeStroke);
    updateDrawInfo();
    drawBoard();
  } else if (currentTab === 'write') {
    draggingText = true;
    dragOffset.x = (parseFloat($('wx').value) || 0) - pt.x;
    dragOffset.y = (parseFloat($('wy').value) || -410) - pt.y;
    // If clicking far away, jump origin to cursor directly
    if (Math.hypot(dragOffset.x, dragOffset.y) > 220) {
      dragOffset.x = 0; dragOffset.y = 0;
      $('wx').value = Math.round(pt.x);
      $('wy').value = Math.round(pt.y);
      drawBoard();
    }
  } else if (currentTab === 'ctrl') {
    $('mx').value = Math.round(pt.x);
    $('my').value = Math.round(pt.y);
    toast(`Move XY set to (${Math.round(pt.x)}, ${Math.round(pt.y)}) mm`);
  }
});

cvs.addEventListener('pointermove', e => {
  const pt = c2w(e.clientX, e.clientY);
  if (currentTab === 'draw' && activeStroke) {
    const last = activeStroke[activeStroke.length - 1];
    if (Math.hypot(pt.x - last.x, pt.y - last.y) >= 4.0) {
      activeStroke.push(pt);
      updateDrawInfo();
      drawBoard();
    }
  } else if (currentTab === 'write' && draggingText) {
    $('wx').value = Math.round(pt.x + dragOffset.x);
    $('wy').value = Math.round(pt.y + dragOffset.y);
    drawBoard();
  }
});

cvs.addEventListener('pointerup', () => { activeStroke = null; draggingText = false; });
cvs.addEventListener('pointercancel', () => { activeStroke = null; draggingText = false; });

function onTextInput() { drawBoard(); }

function autoCenterText() {
  const lines = $('txt').value.replace(/\r/g, '').split('\n');
  const h = Math.max(2, parseFloat($('wh').value) || 25);
  const scale = h / GRID_H;
  let maxCols = 0;
  for (const ln of lines) if (ln.length > maxCols) maxCols = ln.length;
  const widthMm = Math.max(0, (maxCols - 1) * CHAR_ADV + 4) * scale;
  const totalH  = ((lines.length - 1) * LINE_ADV + GRID_H) * scale;
  $('wx').value = Math.round(-widthMm / 2);
  $('wy').value = Math.round(-405 + totalH / 2 - h);
  $('wa').value = 0;
  drawBoard();
}

function autoWrapText() {
  const h = Math.max(2, parseFloat($('wh').value) || 25);
  const charW = CHAR_ADV * (h / GRID_H);
  const maxChars = Math.max(4, Math.floor(540 / charW));
  const raw = $('txt').value.replace(/\r/g, '').replace(/\n+/g, ' ').trim();
  const words = raw.split(/\s+/);
  let out = [], line = '';
  for (const w of words) {
    if (!line) { line = w; }
    else if (line.length + 1 + w.length <= maxChars) { line += ' ' + w; }
    else { out.push(line); line = w; }
  }
  if (line) out.push(line);
  $('txt').value = out.join('\n');
  autoCenterText();
}

function updateDrawInfo() {
  const pts = sketchPaths.reduce((a, p) => a + p.length, 0);
  $('drawInfo').textContent = `${sketchPaths.length} stroke${sketchPaths.length===1?'':'s'} (${pts} pts)`;
}
function undoStroke() { sketchPaths.pop(); updateDrawInfo(); drawBoard(); }
function clearSketch() { sketchPaths = []; updateDrawInfo(); drawBoard(); }
function addTestBox() {
  sketchPaths.push([
    {x:-80,y:-360},{x:80,y:-360},{x:80,y:-460},{x:-80,y:-460},{x:-80,y:-360}
  ]);
  updateDrawInfo(); drawBoard();
}

async function cmd(url) {
  try {
    const r = await fetch(url);
    const t = await r.text();
    if (!r.ok) toast(t, true); else if (t && t !== 'OK') toast(t);
  } catch (e) { toast('Connection error', true); }
  refresh();
}

function jog(sx, sy) {
  const st = parseFloat($('jogStep').value) || 20;
  cmd(`/jog?dx=${sx*st}&dy=${sy*st}`);
}

async function sendWrite() {
  const { allOk } = getTextStrokes();
  if (!allOk) {
    toast('Text is partly out of reach! Drag or Auto-Center into the blue workspace.', true);
    return;
  }
  const body =
    'text=' + v('txt') +
    '&x=' + v('wx') +
    '&y=' + v('wy') +
    '&h=' + v('wh') +
    '&a=' + v('wa') +
    '&autoHome=' + ($('wAutoHome').checked ? '1' : '0') +
    '&parkAfter=' + ($('wPark').checked ? '1' : '0');
  try {
    const r = await fetch('/write', {
      method: 'POST',
      headers: {'Content-Type': 'application/x-www-form-urlencoded'},
      body
    });
    const t = await r.text();
    if (!r.ok) toast(t, true); else toast('Started writing!');
  } catch (e) { toast('Failed to send write job', true); }
  refresh();
}

async function sendSketch() {
  if (sketchPaths.length === 0) { toast('Draw something on the whiteboard first', true); return; }
  const bad = sketchPaths.some(poly => poly.some(p => !isReachable(p.x, p.y)));
  if (bad) { toast('Some sketch points are out of reach!', true); return; }
  const encoded = sketchPaths
    .map(poly => poly.map(p => `${p.x.toFixed(1)},${p.y.toFixed(1)}`).join(';'))
    .join('|');
  const body =
    'paths=' + encodeURIComponent(encoded) +
    '&autoHome=' + ($('dAutoHome').checked ? '1' : '0') +
    '&parkAfter=' + ($('dPark').checked ? '1' : '0');
  try {
    const r = await fetch('/draw', {
      method: 'POST',
      headers: {'Content-Type': 'application/x-www-form-urlencoded'},
      body
    });
    const t = await r.text();
    if (!r.ok) toast(t, true); else toast('Started drawing sketch!');
  } catch (e) { toast('Failed to send sketch', true); }
  refresh();
}

async function loadConfig() {
  try {
    const c = await (await fetch('/config')).json();
    $('cPenUp').value = c.penUpUs;
    $('cPenDown').value = c.penDownUs;
    $('cSettle').value = c.penSettleMs;
    $('cDrawSpd').value = c.drawSpeed;
    $('cTravSpd').value = c.travelSpeed;
    $('wAutoHome').checked = !!c.autoHome;
    $('dAutoHome').checked = !!c.autoHome;
    $('wPark').checked = !!c.parkAfter;
    $('dPark').checked = !!c.parkAfter;
    G.l1 = c.l1; G.l2 = c.l2;
    G.j1Min = c.j1Min; G.j1Max = c.j1Max;
    G.j2Min = c.j2Min; G.j2Max = c.j2Max;
    $('cL1').value = c.l1;
    $('cL2').value = c.l2;
    $('cJ1Min').value = c.j1Min;
    $('cJ1Max').value = c.j1Max;
    $('cJ2Min').value = c.j2Min;
    $('cJ2Max').value = c.j2Max;
    $('cJ1Home').value = c.j1Home;
    $('cJ2Home').value = c.j2Home;
    $('cM1T').value = c.m1Teeth;
    $('cM2T').value = c.m2Teeth;
    $('cMs').value = String(c.microsteps);
    $('cM1Inv').checked = !!c.m1Inv;
    $('cM2Inv').checked = !!c.m2Inv;
    $('j1Lbl').textContent = `J1 (${c.j1Min}..${c.j1Max}°)`;
    $('j2Lbl').textContent = `J2 (${c.j2Min}..${c.j2Max}°)`;
    wsCanvas = null;
    drawBoard();
  } catch (_) {}
}

function resetGeomDefaults() {
  $('cL1').value = 325; $('cL2').value = 310;
  $('cJ1Min').value = -170; $('cJ1Max').value = -19; $('cJ1Home').value = -19;
  $('cJ2Min').value = -145; $('cJ2Max').value = 145; $('cJ2Home').value = -145;
  $('cM1T').value = 19; $('cM2T').value = 19; $('cMs').value = '16';
  $('cM1Inv').checked = true; $('cM2Inv').checked = true;
}

async function saveConfig() {
  const body =
    'penUpUs=' + v('cPenUp') +
    '&penDownUs=' + v('cPenDown') +
    '&penSettleMs=' + v('cSettle') +
    '&drawSpeed=' + v('cDrawSpd') +
    '&travelSpeed=' + v('cTravSpd') +
    '&autoHome=' + ($('wAutoHome').checked ? '1' : '0') +
    '&parkAfter=' + ($('wPark').checked ? '1' : '0') +
    '&l1=' + v('cL1') +
    '&l2=' + v('cL2') +
    '&j1Min=' + v('cJ1Min') +
    '&j1Max=' + v('cJ1Max') +
    '&j2Min=' + v('cJ2Min') +
    '&j2Max=' + v('cJ2Max') +
    '&j1Home=' + v('cJ1Home') +
    '&j2Home=' + v('cJ2Home') +
    '&m1Teeth=' + v('cM1T') +
    '&m2Teeth=' + v('cM2T') +
    '&microsteps=' + v('cMs') +
    '&m1Inv=' + ($('cM1Inv').checked ? '1' : '0') +
    '&m2Inv=' + ($('cM2Inv').checked ? '1' : '0');
  try {
    const r = await fetch('/config', {
      method: 'POST',
      headers: {'Content-Type': 'application/x-www-form-urlencoded'},
      body
    });
    const t = await r.text();
    toast(t, !r.ok);
    if (r.ok) await loadConfig();
  } catch (e) { toast('Save failed', true); }
}

async function scanWiFi() {
  $('netList').innerHTML = '<div class="hint">Scanning nearby networks...</div>';
  try {
    const r = await fetch('/wifi/scan');
    if (!r.ok) { $('netList').innerHTML = `<div class="errtxt">${await r.text()}</div>`; return; }
    const nets = await r.json();
    nets.sort((a,b) => b.rssi - a.rssi);
    if (!nets.length) { $('netList').innerHTML = '<div class="hint">No networks found.</div>'; return; }
    $('netList').innerHTML = '';
    for (const n of nets) {
      const div = document.createElement('div');
      div.className = 'netitem';
      div.innerHTML = `<span><b>${n.ssid.replace(/[<>&]/g,'')}</b> ${n.open ? '(Open)' : '🔒'}</span><span style="color:var(--mut);font-size:12px">${n.rssi} dBm</span>`;
      div.onclick = () => { $('wifiSsid').value = n.ssid; $('wifiPass').focus(); };
      $('netList').appendChild(div);
    }
  } catch (e) { $('netList').innerHTML = '<div class="errtxt">Scan failed</div>'; }
}

async function saveWiFi() {
  const body = 'ssid=' + v('wifiSsid') + '&pass=' + v('wifiPass');
  try {
    const r = await fetch('/wifi/save', {
      method: 'POST',
      headers: {'Content-Type': 'application/x-www-form-urlencoded'},
      body
    });
    toast(await r.text(), !r.ok);
  } catch (e) { toast('Failed to save Wi-Fi', true); }
}

async function forgetWiFi() {
  if (!confirm('Clear saved Wi-Fi and reboot into AP mode (PenWriter)?')) return;
  try {
    const r = await fetch('/wifi/forget', { method: 'POST' });
    toast(await r.text(), !r.ok);
  } catch (e) { toast('Failed', true); }
}

async function refresh() {
  try {
    const d = await (await fetch('/status')).json();
    Object.assign(S, d);
    $('connDot').className = 'dot ' + (d.busy ? 'busy' : 'on');
    $('netBadge').textContent = `${d.wifiMode}: ${d.ip} (${d.host})`;
    $('sXY').textContent = `${d.x.toFixed(1)}, ${d.y.toFixed(1)}`;
    $('sJ').textContent  = `${d.j1.toFixed(1)}° / ${d.j2.toFixed(1)}°`;
    $('sPM').textContent = `${d.pen ? 'DOWN' : 'UP'} / ${d.enabled ? 'ON' : 'OFF'}`;
    $('sHS').textContent = `${d.homed ? 'YES' : 'NO'} / ${d.sw1}:${d.sw2}`;
    $('sMsg').textContent = `${d.busy ? '[BUSY] ' : ''}${d.msg}`;
    const pct = d.progTotal > 0 ? Math.min(100, Math.round(100 * d.progDone / d.progTotal)) : (d.busy ? 100 : 0);
    $('progFill').style.width = pct + '%';
    $('sProg').textContent = d.progTotal > 0 ? `${d.progDone}/${d.progTotal} (${pct}%)` : '';
    $('wifiInfo').textContent = `Mode: ${d.wifiMode} | Network: ${d.ssid} | IP: ${d.ip} | mDNS: http://${d.host}/`;
    drawBoard();
  } catch (_) {
    $('connDot').className = 'dot';
    $('sMsg').textContent = 'Disconnected (retrying...)';
  }
}

loadConfig();
autoCenterText();
refresh();
setInterval(refresh, 450);
</script>
</body>
</html>
)rawliteral";
