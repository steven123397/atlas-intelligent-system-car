#!/usr/bin/env python3
"""
手机遥控与自动循迹总控 Web 服务。

默认 dry-run，不会驱动车轮。Atlas 后台服务使用 --live 打开真实串口。
手机连接 SmartCar-Atlas 后访问 http://192.168.1.100:9000。
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(CURRENT_DIR)
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from src.comm.dry_run_comm import DryRunComm
from src.comm.stm32_serial import Stm32Serial


CONTROL_HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no">
<title>SmartCar 控制台</title>
<style>
:root {
  --bg:#0d1117;
  --panel:#161b22;
  --panel-2:#1f2933;
  --line:#30363d;
  --text:#f0f6fc;
  --muted:#8b949e;
  --green:#238636;
  --green-2:#2ea043;
  --orange:#f0883e;
  --red:#da3633;
  --blue:#2f81f7;
}
* { margin:0; padding:0; box-sizing:border-box; -webkit-tap-highlight-color:transparent; }
html, body { min-height:100%; }
body {
  background:var(--bg);
  color:var(--text);
  font-family:"Microsoft YaHei", "Segoe UI", sans-serif;
  min-height:100vh;
  display:flex;
  flex-direction:column;
  user-select:none;
  touch-action:manipulation;
}
.topbar {
  display:flex;
  justify-content:space-between;
  align-items:center;
  gap:12px;
  padding:12px 14px;
  border-bottom:1px solid var(--line);
  background:#010409;
}
.title { font-size:18px; font-weight:800; letter-spacing:0; }
.pill {
  max-width:48vw;
  font-size:12px;
  padding:6px 10px;
  border-radius:999px;
  background:var(--panel-2);
  color:var(--muted);
  overflow:hidden;
  text-overflow:ellipsis;
  white-space:nowrap;
}
.pill.on { background:#0f3d25; color:#7ee787; }
.pill.warn { background:#4a2d12; color:#ffa657; }
.pill.err { background:#4a1212; color:#ff7b72; }
.main {
  width:min(100%,520px);
  margin:0 auto;
  flex:1;
  display:flex;
  flex-direction:column;
  gap:12px;
  padding:14px;
}
.status-grid {
  display:grid;
  grid-template-columns:1fr 1fr;
  gap:8px;
}
.metric {
  background:var(--panel);
  border:1px solid var(--line);
  border-radius:8px;
  padding:10px;
  min-width:0;
}
.metric-label { color:var(--muted); font-size:12px; margin-bottom:4px; }
.metric-value {
  color:var(--text);
  font-size:15px;
  font-weight:750;
  min-height:21px;
  overflow-wrap:anywhere;
}
.metric-wide { grid-column:1 / -1; }
.actions {
  display:grid;
  grid-template-columns:1fr 1fr 1fr;
  gap:8px;
}
button {
  border:0;
  border-radius:8px;
  color:#fff;
  font-weight:800;
  font-size:15px;
  min-height:52px;
  touch-action:none;
}
button:disabled { opacity:.42; }
button:active { transform:scale(.98); }
.arm { background:var(--green); }
.arm.on { background:#8957e5; }
.auto { background:var(--blue); }
.auto.on { background:var(--orange); }
.estop { background:var(--red); }
.speed-bar {
  display:grid;
  grid-template-columns:repeat(3,1fr);
  gap:8px;
}
.speed-btn {
  min-height:44px;
  background:var(--panel);
  border:1px solid var(--line);
  color:var(--text);
}
.speed-btn.active { border-color:var(--orange); background:#4a2d12; color:#ffa657; }
.telemetry {
  display:grid;
  grid-template-columns:1fr 1fr 1fr;
  gap:8px;
}
.telemetry .metric-value { font-size:20px; color:#ffa657; }
.joy-wrap {
  display:flex;
  justify-content:center;
  padding:8px 0 2px;
}
.joystick {
  width:min(78vw,330px);
  aspect-ratio:1;
  position:relative;
  border-radius:50%;
  background:radial-gradient(circle at 50% 50%, #21262d 0 28%, #161b22 29% 57%, #0d1117 58% 100%);
  border:2px solid #484f58;
  box-shadow:inset 0 0 0 1px #010409;
  touch-action:none;
}
.joystick::before,
.joystick::after {
  content:"";
  position:absolute;
  background:#30363d;
  pointer-events:none;
}
.joystick::before { left:10%; right:10%; top:50%; height:2px; transform:translateY(-50%); }
.joystick::after { top:10%; bottom:10%; left:50%; width:2px; transform:translateX(-50%); }
.knob {
  width:78px;
  height:78px;
  border-radius:50%;
  position:absolute;
  top:50%;
  left:50%;
  transform:translate(-50%,-50%);
  background:radial-gradient(circle at 35% 30%, #ffa657, #f0883e 45%, #bc4c00);
  border:2px solid #ffa657;
  box-shadow:0 12px 26px rgba(0,0,0,.45);
  pointer-events:none;
}
.joystick.active { border-color:#ffa657; }
.hint {
  color:var(--muted);
  font-size:12px;
  line-height:1.45;
  min-height:34px;
}
@media (max-width:360px) {
  .actions { grid-template-columns:1fr; }
  .knob { width:68px; height:68px; }
}
</style>
</head>
<body>
<div class="topbar">
  <div class="title">SmartCar 控制台</div>
  <div class="pill" id="status">连接中</div>
</div>
<main class="main">
  <section class="status-grid">
    <div class="metric"><div class="metric-label">串口锁</div><div class="metric-value" id="armed">-</div></div>
    <div class="metric"><div class="metric-label">自动循迹</div><div class="metric-value" id="auto">-</div></div>
    <div class="metric"><div class="metric-label">手动覆盖</div><div class="metric-value" id="manual">-</div></div>
    <div class="metric"><div class="metric-label">速度档</div><div class="metric-value" id="speedText">中</div></div>
    <div class="metric metric-wide"><div class="metric-label">YOLO 模式</div><div class="metric-value" id="yoloMode">MONITOR</div></div>
    <div class="metric metric-wide"><div class="metric-label">最后命令</div><div class="metric-value" id="lastCmd">-</div></div>
    <div class="metric metric-wide"><div class="metric-label">错误</div><div class="metric-value" id="lastErr">-</div></div>
  </section>

  <section class="actions">
    <button class="arm" id="armBtn">启动锁</button>
    <button class="auto" id="autoBtn">自动循迹</button>
    <button class="estop" id="estopBtn">急停</button>
  </section>

  <section class="speed-bar" id="yoloModes">
    <button class="speed-btn yolo-btn" data-mode="OFF">YOLO 关</button>
    <button class="speed-btn yolo-btn active" data-mode="MONITOR">只识别</button>
    <button class="speed-btn yolo-btn" data-mode="ACTIVE">参与控制</button>
  </section>

  <section class="speed-bar">
    <button class="speed-btn" data-speed="150" data-label="慢">慢</button>
    <button class="speed-btn active" data-speed="300" data-label="中">中</button>
    <button class="speed-btn" data-speed="450" data-label="快">快</button>
  </section>

  <section class="telemetry">
    <div class="metric"><div class="metric-label">vx</div><div class="metric-value" id="vx">0</div></div>
    <div class="metric"><div class="metric-label">wz</div><div class="metric-value" id="wz">0</div></div>
    <div class="metric"><div class="metric-label">方向</div><div class="metric-value" id="gear">停</div></div>
  </section>

  <section class="joy-wrap">
    <div class="joystick" id="joystick">
      <div class="knob" id="knob"></div>
    </div>
  </section>
  <div class="hint" id="hint">打开自动循迹后，摇杆有输入会临时覆盖自动命令；回中后自动恢复。</div>
</main>
<script>
var armed=false, autoOn=false, manual=false, yoloMode="MONITOR";
var speed=300, speedLabel='中', turn=400;
var holdTimer=null, dragging=false, currentCmd=null;
var joystick=document.getElementById('joystick');
var knob=document.getElementById('knob');
var deadzone=0.12;
var manualToken=0;
var manualSession='joy-'+Date.now().toString(36)+'-'+Math.random().toString(36).slice(2);
var joyInFlight=false;
var joyPending=null;

function postCmd(cmd){
  return fetch('/cmd',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(cmd)})
    .then(function(r){return r.json();})
    .catch(function(e){return {ok:false,last_error:String(e)};});
}
function queueJoy(cmd){
  joyPending=cmd;
  pumpJoy();
}
function pumpJoy(){
  if(joyInFlight || !joyPending) return;
  var cmd=joyPending;
  joyPending=null;
  joyInFlight=true;
  postCmd(cmd).then(function(s){
    if(!s.ok && s.last_error){ document.getElementById('lastErr').textContent=s.last_error; }
  }).finally(function(){
    joyInFlight=false;
    if(joyPending) pumpJoy();
  });
}
function setStatusClass(ok){
  var el=document.getElementById('status');
  if(!ok){ el.className='pill err'; return; }
  if(armed){ el.className='pill on'; return; }
  if(autoOn){ el.className='pill warn'; return; }
  el.className='pill';
}
function refreshStatus(){
  fetch('/api/status').then(function(r){return r.json();}).then(function(s){
    armed=!!s.armed;
    autoOn=!!s.auto_active;
    manual=!!s.manual_active;
    yoloMode=(s.yolo_mode || 'MONITOR').toUpperCase();
    document.getElementById('status').textContent=(s.dry_run?'dry-run':'live')+' / '+s.control_mode;
    setStatusClass(s.ok);
    document.getElementById('armed').textContent=armed?'已启动':'未启动';
    document.getElementById('auto').textContent=autoOn?'开启':'关闭';
    document.getElementById('manual').textContent=manual?'覆盖中':'空闲';
    document.getElementById('yoloMode').textContent=yoloMode;
    document.querySelectorAll('.yolo-btn').forEach(function(b){b.classList.toggle('active', b.dataset.mode===yoloMode);});
    document.getElementById('lastCmd').textContent=s.last_cmd || '-';
    document.getElementById('lastErr').textContent=s.last_error || '-';
    document.getElementById('armBtn').textContent=armed?'关闭锁':'启动锁';
    document.getElementById('armBtn').classList.toggle('on', armed);
    document.getElementById('autoBtn').textContent=autoOn?'关闭自动':'自动循迹';
    document.getElementById('autoBtn').classList.toggle('on', autoOn);
  }).catch(function(){
    document.getElementById('status').textContent='已断开';
    document.getElementById('status').className='pill err';
  });
}
function setJoy(dx, dy){
  knob.style.transform='translate(calc(-50% + '+dx+'px), calc(-50% + '+dy+'px))';
}
function zeroJoy(){
  setJoy(0,0);
  document.getElementById('vx').textContent='0';
  document.getElementById('wz').textContent='0';
  document.getElementById('gear').textContent='停';
}
function sendCurrent(){
  if(!currentCmd) return;
  queueJoy(currentCmd);
}
function updateMove(e){
  if(!dragging) return;
  var r=joystick.getBoundingClientRect();
  var x=e.clientX-r.left-r.width/2;
  var y=e.clientY-r.top-r.height/2;
  var maxR=r.width/2-42;
  var dist=Math.sqrt(x*x+y*y);
  if(dist>maxR){ x=x/dist*maxR; y=y/dist*maxR; dist=maxR; }
  setJoy(x,y);
  var nx=x/maxR;
  var ny=-y/maxR;
  if(Math.sqrt(nx*nx+ny*ny)<deadzone){
    currentCmd={type:'release', token:manualToken, session:manualSession};
    document.getElementById('vx').textContent='0';
    document.getElementById('wz').textContent='0';
    document.getElementById('gear').textContent='停';
  } else {
    var vx=Math.round(ny*speed);
    var displayWz=Math.round(nx*turn);
    var wz=vx < -30 ? -displayWz : displayWz;
    currentCmd={type:'press', vx:vx, wz:wz, token:manualToken, session:manualSession};
    document.getElementById('vx').textContent=String(vx);
    document.getElementById('wz').textContent=String(wz);
    var gear='';
    if(vx>30) gear+='前';
    if(vx<-30) gear+='后';
    if(displayWz>30) gear+='右';
    if(displayWz<-30) gear+='左';
    document.getElementById('gear').textContent=gear || '停';
  }
  sendCurrent();
}
function startJoy(e){
  manualToken += 1;
  dragging=true;
  joystick.classList.add('active');
  joystick.setPointerCapture && joystick.setPointerCapture(e.pointerId);
  updateMove(e);
  holdTimer=setInterval(sendCurrent, 120);
  e.preventDefault();
}
function endJoy(){
  if(!dragging) return;
  var token=manualToken;
  dragging=false;
  joystick.classList.remove('active');
  if(holdTimer){ clearInterval(holdTimer); holdTimer=null; }
  currentCmd=null;
  joyPending=null;
  zeroJoy();
  queueJoy({type:'release', token:token, session:manualSession});
  manualToken += 1;
  setTimeout(refreshStatus, 80);
}
document.getElementById('armBtn').addEventListener('click', function(){
  postCmd({type:armed?'disarm':'arm'}).then(refreshStatus);
});
document.getElementById('autoBtn').addEventListener('click', function(){
  postCmd({type:autoOn?'stop_auto':'start_auto'}).then(refreshStatus);
});
document.querySelectorAll('.yolo-btn').forEach(function(btn){
  btn.addEventListener('click', function(){
    postCmd({type:'set_yolo_mode', mode:btn.dataset.mode}).then(refreshStatus);
  });
});
document.getElementById('estopBtn').addEventListener('click', function(){
  endJoy();
  postCmd({type:'estop'}).then(refreshStatus);
});
document.querySelectorAll('.speed-btn:not(.yolo-btn)').forEach(function(btn){
  btn.addEventListener('click',function(){
    document.querySelectorAll('.speed-btn:not(.yolo-btn)').forEach(function(b){b.classList.remove('active');});
    btn.classList.add('active');
    speed=parseInt(btn.dataset.speed,10);
    speedLabel=btn.dataset.label;
    document.getElementById('speedText').textContent=speedLabel;
  });
});
joystick.addEventListener('pointerdown',startJoy);
joystick.addEventListener('pointermove',updateMove);
document.addEventListener('pointerup',endJoy);
document.addEventListener('pointercancel',endJoy);
document.addEventListener('visibilitychange',function(){ if(document.hidden) endJoy(); });
setInterval(function(){ if(armed) postCmd({type:'heartbeat'}); }, 200);
setInterval(refreshStatus, 600);
window.addEventListener('beforeunload', function(){
  try {
    navigator.sendBeacon('/cmd', new Blob([JSON.stringify({type:'release', token:manualToken, session:manualSession})], {type:'application/json'}));
  } catch(e) {}
});
refreshStatus();
</script>
</body>
</html>"""


class RemoteControlServer:
    def __init__(
        self,
        port: int = 9000,
        serial_device: str = "/dev/ttyUSB0",
        baudrate: int = 115200,
        dry_run: bool = True,
    ):
        self.port = int(port)
        self.dry_run = bool(dry_run)
        self.serial_device = serial_device
        self.baudrate = int(baudrate)
        self.comm: DryRunComm | Stm32Serial | None = None
        self._comm_open = False
        self._stop_event = threading.Event()
        self._lock = threading.RLock()
        self._mode_lock = threading.Lock()
        self._watchdog_thread: threading.Thread | None = None
        self._auto_thread: threading.Thread | None = None
        self._armed = False
        self._manual_active = False
        self._manual_token = 0
        self._manual_session = ""
        self._manual_last_press = 0.0
        self._manual_timeout = 0.25
        self._client_timeout = 4.0
        self._auto_enabled = False
        self._hb_seq = 0
        self._last_cmd = ""
        self._last_error = ""
        self._last_client_ip = ""
        self._last_client_seen = 0.0
        self._last_serial_send = 0.0
        self._auto_process: subprocess.Popen | None = None
        self._auto_log_path = os.path.join(PROJECT_ROOT, "tmp", "auto_latest.jsonl")
        self._auto_process_log_path = os.path.join(PROJECT_ROOT, "tmp", "auto_process.log")
        self._yolo_mode_path = os.path.join(PROJECT_ROOT, "tmp", "yolo_mode.txt")
        os.makedirs(os.path.dirname(self._yolo_mode_path), exist_ok=True)
        if not os.path.exists(self._yolo_mode_path):
            with open(self._yolo_mode_path, "w", encoding="utf-8") as fh:
                fh.write("MONITOR\n")
        self._auto_log_pos = 0
        self._auto_last_command = ""
        self._auto_last_frame = 0
        self._auto_last_seen = 0.0

    def _init_comm(self) -> None:
        if self.dry_run:
            self.comm = DryRunComm(min_send_interval=0.05)
        else:
            self.comm = Stm32Serial(
                device=self.serial_device,
                baudrate=self.baudrate,
                read_timeout=0.1,
                min_send_interval=0.05,
            )

    def _ensure_comm_open(self) -> bool:
        with self._lock:
            if self.comm is None:
                self._init_comm()
            if self._comm_open:
                return True
            if self.comm is None:
                self._last_error = "comm is not initialized"
                return False
            try:
                self.comm.open()
                self._comm_open = True
                self._last_error = ""
                print("  COMM opened", flush=True)
                return True
            except Exception as exc:
                self._last_error = f"open serial failed: {exc}"
                print(f"  COMM ERROR: {self._last_error}", flush=True)
                return False

    def _close_comm(self) -> None:
        with self._lock:
            comm = self.comm
            self.comm = None
            self._comm_open = False
        if comm is not None:
            try:
                comm.close()
                print("  COMM closed", flush=True)
            except Exception as exc:
                print(f"  COMM close error: {exc}", flush=True)

    def _send(self, command: str, source: str = "manual") -> bool:
        with self._lock:
            self._last_cmd = f"{source}: {command}"
            self._last_serial_send = time.monotonic()
            if self.comm is None or not self._comm_open:
                self._last_error = "comm is not open"
                return False
            try:
                result = self.comm.send_line(command)
                line = result.line or ""
                print(f"  TX[{source}]: {command} -> {result.status} {line}", flush=True)
                if result.status == "OK":
                    self._last_error = ""
                    return True
                self._last_error = line or result.status
                return False
            except Exception as exc:
                self._last_error = f"{command}: {exc}"
                print(f"  TX ERROR: {self._last_error}", flush=True)
                return False

    def _arm(self) -> bool:
        if not self._ensure_comm_open():
            with self._lock:
                self._armed = False
            return False
        ok = True
        for command in ("PING", "ST", "MODE RC", "ARM", "HB 1"):
            ok = self._send(command, "arm") and ok
        with self._lock:
            self._armed = ok
            self._manual_active = False
            if ok:
                self._hb_seq = 1
                self._last_client_seen = time.monotonic()
        if ok and not self._start_vision("arm"):
            print(f"  VISION start failed: {self._last_error}", flush=True)
        return ok

    def _safe_disarm(self, reason: str, stop_auto: bool = False) -> None:
        if stop_auto:
            self._stop_auto(reason, stop_vision=True)
        with self._lock:
            was_armed = self._armed
            comm_open = self._comm_open
            self._armed = False
            self._manual_active = False
            self._manual_last_press = 0.0
        should_send = was_armed or reason == "estop"
        if should_send and (comm_open or self._ensure_comm_open()):
            self._send("S", reason)
            self._send("DISARM", reason)
        self._close_comm()
        print(f"  REMOTE {reason}: disarmed", flush=True)

    def _auto_command(self) -> list[str]:
        command = [
            sys.executable,
            os.path.join(PROJECT_ROOT, "src", "main.py"),
            "--source", "camera",
            "--camera-id", "0",
            "--comm", "dry-run",
            "--serial", self.serial_device,
            "--web-stream",
            "--web-port", "8080",
            "--runtime-log", self._auto_log_path,
            "--no-detector-ok",
        ]
        return command

    def _start_vision(self, reason: str) -> bool:
        if self._refresh_auto_state():
            return True
        os.makedirs(os.path.join(PROJECT_ROOT, "tmp"), exist_ok=True)
        try:
            with open(self._auto_log_path, "w", encoding="utf-8"):
                pass
            process_log = open(self._auto_process_log_path, "w", encoding="utf-8")
            self._auto_log_pos = 0
            process = subprocess.Popen(
                self._auto_command(),
                cwd=PROJECT_ROOT,
                stdout=process_log,
                stderr=subprocess.STDOUT,
            )
            process_log.close()
        except Exception as exc:
            with self._lock:
                self._last_error = f"start auto failed: {exc}"
            return False
        time.sleep(0.15)
        if process.poll() is not None:
            with self._lock:
                self._last_error = f"vision exited immediately: code={process.returncode}; see tmp/auto_process.log"
            return False
        with self._lock:
            self._auto_process = process
            self._last_error = ""
            self._last_cmd = f"vision: START ({reason})"
        print(f"  VISION started pid={process.pid}", flush=True)
        return True

    def _start_auto(self) -> bool:
        if not self._start_vision("auto"):
            return False
        with self._lock:
            self._auto_enabled = True
            self._last_cmd = "auto: ENABLE"
        return True

    def _stop_auto(self, reason: str, stop_vision: bool = False) -> None:
        with self._lock:
            self._auto_enabled = False
            if not stop_vision:
                self._last_cmd = "auto: DISABLE"
                return
        self._stop_vision(reason)

    def _stop_vision(self, reason: str) -> None:
        with self._lock:
            process = self._auto_process
            self._auto_process = None
            self._auto_last_command = ""
        if process is None:
            return
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=1.0)
        with self._lock:
            self._auto_enabled = False
            self._last_cmd = "vision: STOP"
        print(f"  VISION {reason}: stopped code={process.returncode}", flush=True)

    def _refresh_auto_state(self) -> bool:
        with self._lock:
            process = self._auto_process
        if process is None:
            return False
        return_code = process.poll()
        if return_code is None:
            return True
        with self._lock:
            self._auto_process = None
            self._auto_enabled = False
            self._last_error = f"vision exited: code={return_code}; see tmp/auto_process.log"
        return False

    def _send_heartbeat(self) -> None:
        with self._lock:
            if not self._armed:
                return
            self._hb_seq += 1
            seq = self._hb_seq
        self._send(f"HB {seq}", "hb")

    def _watchdog(self) -> None:
        while not self._stop_event.wait(0.1):
            now = time.monotonic()
            with self._lock:
                armed = self._armed
                client_stale = armed and self._last_client_seen > 0 and (now - self._last_client_seen) > self._client_timeout
                need_hb = armed and (now - self._last_serial_send) > 0.2
                manual_expired = (
                    armed
                    and self._manual_active
                    and self._manual_last_press > 0
                    and (now - self._manual_last_press) > self._manual_timeout
                )
            if client_stale:
                self._safe_disarm("client timeout", stop_auto=False)
            elif manual_expired:
                with self._lock:
                    self._manual_active = False
                    self._manual_last_press = 0.0
                self._send("S", "manual-timeout")
            elif need_hb:
                self._send_heartbeat()

    def _auto_forwarder(self) -> None:
        while not self._stop_event.wait(0.05):
            self._refresh_auto_state()
            for command in self._read_auto_commands():
                with self._lock:
                    self._auto_last_command = command
                    can_send = (
                        self._armed
                        and self._auto_enabled
                        and not self._manual_active
                        and self._auto_process is not None
                    )
                if can_send:
                    self._send_auto_command(command)

    def _read_auto_commands(self) -> list[str]:
        if not os.path.exists(self._auto_log_path):
            return []
        commands: list[str] = []
        try:
            with open(self._auto_log_path, "r", encoding="utf-8") as fh:
                fh.seek(self._auto_log_pos)
                for line in fh:
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        record = json.loads(line)
                    except json.JSONDecodeError:
                        continue
                    command = str(record.get("motion_command") or record.get("serial_tx") or "").strip()
                    if command:
                        commands.append(command)
                        with self._lock:
                            self._auto_last_frame = int(record.get("frame_id") or 0)
                            self._auto_last_seen = time.monotonic()
                self._auto_log_pos = fh.tell()
        except OSError as exc:
            with self._lock:
                self._last_error = f"read auto log failed: {exc}"
        return commands

    def _send_auto_command(self, command: str) -> bool:
        normalized = " ".join(command.strip().upper().split())
        if normalized == "S" or normalized.startswith("V "):
            return self._send(normalized, "auto")
        return False

    def _record_client(self, ip: str) -> None:
        with self._lock:
            self._last_client_ip = ip
            self._last_client_seen = time.monotonic()

    def _handle_press(
        self,
        vx: int,
        wz: int,
        token: int | None = None,
        session: str = "",
    ) -> bool:
        session_id = str(session or "").strip()
        with self._lock:
            armed = self._armed
            if session_id and session_id != self._manual_session:
                self._manual_session = session_id
                self._manual_token = int(token or 0)
            elif token is not None:
                if token < self._manual_token:
                    self._last_error = f"stale manual token: {token}"
                    return False
                if token > self._manual_token:
                    self._manual_token = token
            self._manual_active = True
            self._manual_last_press = time.monotonic()
        if not armed:
            self._last_error = "serial lock is not armed"
            with self._lock:
                self._manual_active = False
                self._manual_last_press = 0.0
            return False
        vx = max(-1000, min(1000, int(vx)))
        wz = max(-1000, min(1000, int(wz)))
        if abs(vx) < 10 and abs(wz) < 10:
            return self._send("S", "manual")
        return self._send(f"V {vx} 0 {wz}", "manual")

    def _handle_release(self, token: int | None = None, session: str = "") -> bool:
        session_id = str(session or "").strip()
        with self._lock:
            if session_id and self._manual_session and session_id != self._manual_session:
                return True
            armed = self._armed
            was_manual = self._manual_active
            if token is not None:
                if token < self._manual_token:
                    return True
                self._manual_token = token + 1
            self._manual_active = False
            self._manual_last_press = 0.0
        if not armed:
            return True
        if was_manual:
            return self._send("S", "manual")
        return True

    def _handle_stop(self) -> bool:
        with self._lock:
            armed = self._armed
            self._manual_active = False
            self._manual_last_press = 0.0
        if not armed:
            self._last_error = "serial lock is not armed"
            return False
        return self._send("S", "manual")

    def _get_yolo_mode(self) -> str:
        try:
            with open(self._yolo_mode_path, "r", encoding="utf-8") as fh:
                mode = fh.read().strip().upper()
        except OSError:
            mode = "MONITOR"
        return mode if mode in {"OFF", "MONITOR", "ACTIVE"} else "MONITOR"

    def _set_yolo_mode(self, mode: str) -> bool:
        normalized = str(mode or "").strip().upper()
        if normalized not in {"OFF", "MONITOR", "ACTIVE"}:
            with self._lock:
                self._last_error = f"invalid YOLO mode: {mode}"
            return False
        temp_path = self._yolo_mode_path + ".tmp"
        try:
            with open(temp_path, "w", encoding="utf-8") as fh:
                fh.write(normalized + "\n")
            os.replace(temp_path, self._yolo_mode_path)
        except OSError as exc:
            with self._lock:
                self._last_error = f"set YOLO mode failed: {exc}"
            return False
        with self._lock:
            self._last_cmd = f"yolo: {normalized}"
            self._last_error = ""
        return True

    def _status(self, client_ip: str = "") -> dict[str, Any]:
        vision_active = self._refresh_auto_state()
        with self._lock:
            if self._manual_active:
                control_mode = "MANUAL_OVERRIDE"
            elif self._auto_enabled and vision_active:
                control_mode = "AUTO"
            elif vision_active:
                control_mode = "VISION"
            elif self._armed:
                control_mode = "ARMED"
            else:
                control_mode = "STOP"
            return {
                "ok": True,
                "mode": control_mode,
                "active": self._armed,
                "control_mode": control_mode,
                "armed": self._armed,
                "manual_active": self._manual_active,
                "auto_active": self._auto_enabled and vision_active,
                "vision_active": vision_active,
                "yolo_mode": self._get_yolo_mode(),
                "dry_run": self.dry_run,
                "comm_open": self._comm_open,
                "last_cmd": self._last_cmd,
                "last_error": self._last_error,
                "client_ip": client_ip or self._last_client_ip,
                "auto_last_command": self._auto_last_command,
                "auto_last_frame": self._auto_last_frame,
                "auto_process_log": self._auto_process_log_path,
            }

    def start(self) -> None:
        print("=" * 52, flush=True)
        print("  SmartCar 手机控制台", flush=True)
        print(f"  模式: {'dry-run' if self.dry_run else 'live serial'}", flush=True)
        if not self.dry_run:
            print(f"  串口: {self.serial_device} @ {self.baudrate}", flush=True)
        print(f"  端口: {self.port}", flush=True)
        print(f"  手机访问: http://192.168.1.100:{self.port}", flush=True)
        print("=" * 52, flush=True)
        print("[1/3] Web 服务启动中", flush=True)
        print("[2/3] 自动循迹进程只输出视觉/决策，总控服务统一下发串口", flush=True)
        print("[3/3] 点击启动锁后才会 ARM；长按方向键临时覆盖自动命令", flush=True)

        self._watchdog_thread = threading.Thread(target=self._watchdog, daemon=True)
        self._watchdog_thread.start()
        self._auto_thread = threading.Thread(target=self._auto_forwarder, daemon=True)
        self._auto_thread.start()
        outer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):
                pass

            def _send_json(self, payload: dict[str, Any], code: int = 200) -> None:
                body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                outer._record_client(self.client_address[0])
                if self.path in ("/", "/index.html"):
                    body = CONTROL_HTML.encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(body)
                elif self.path in ("/api/status", "/ping"):
                    self._send_json(outer._status(self.client_address[0]))
                else:
                    self._send_json({"ok": False, "error": "not found"}, 404)

            def do_POST(self):
                outer._record_client(self.client_address[0])
                if self.path != "/cmd":
                    self._send_json({"ok": False, "error": "not found"}, 404)
                    return
                length = int(self.headers.get("Content-Length", 0))
                data = self.rfile.read(length) if length else b"{}"
                try:
                    cmd = json.loads(data)
                except json.JSONDecodeError:
                    cmd = {}
                ok = outer._process_command(cmd)
                status = outer._status(self.client_address[0])
                status["ok"] = ok
                self._send_json(status)

        server = ThreadingHTTPServer(("0.0.0.0", self.port), Handler)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            print("\n正在关闭...", flush=True)
        finally:
            self._stop_event.set()
            self._stop_auto("shutdown", stop_vision=True)
            self._safe_disarm("shutdown", stop_auto=False)
            server.server_close()
            print("已关闭", flush=True)

    def _process_command(self, cmd: dict[str, Any]) -> bool:
        ctype = str(cmd.get("type", ""))
        if ctype in {"arm", "start"}:
            with self._mode_lock:
                return self._arm()
        if ctype in {"disarm", "cancel"}:
            with self._mode_lock:
                self._safe_disarm(ctype, stop_auto=True)
            return True
        if ctype == "start_auto":
            with self._mode_lock:
                return self._start_auto()
        if ctype == "stop_auto":
            with self._mode_lock:
                self._stop_auto(ctype)
            return True
        if ctype == "set_yolo_mode":
            return self._set_yolo_mode(str(cmd.get("mode", "")))
        if ctype == "estop":
            with self._mode_lock:
                self._safe_disarm(ctype, stop_auto=True)
            return True
        if ctype in {"press", "move"}:
            token = cmd.get("token")
            token_int = None if token is None else int(token)
            return self._handle_press(
                int(cmd.get("vx", 0)),
                int(cmd.get("wz", cmd.get("vz", 0))),
                token=token_int,
                session=str(cmd.get("session", "")),
            )
        if ctype == "release":
            token = cmd.get("token")
            token_int = None if token is None else int(token)
            return self._handle_release(
                token=token_int,
                session=str(cmd.get("session", "")),
            )
        if ctype == "stop":
            return self._handle_stop()
        if ctype == "heartbeat":
            with self._lock:
                armed = self._armed
            if armed:
                self._send_heartbeat()
            return armed
        self._last_error = f"unknown command type: {ctype}"
        return False


def main() -> None:
    parser = argparse.ArgumentParser(description="SmartCar 手机控制台")
    parser.add_argument("--port", type=int, default=9000)
    parser.add_argument("--serial", default="/dev/ttyUSB0")
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument("--dry-run", action="store_true", help="只记录和模拟命令；默认即为 dry-run")
    parser.add_argument("--live", action="store_true", help="打开真实串口控制，必须架空车轮后再使用")
    args = parser.parse_args()
    if args.dry_run and args.live:
        parser.error("--dry-run and --live cannot be used together")

    server = RemoteControlServer(
        port=args.port,
        serial_device=args.serial,
        baudrate=args.baudrate,
        dry_run=not args.live,
    )

    def handle_sig(sig, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)
    server.start()


if __name__ == "__main__":
    main()
