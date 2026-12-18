#!/usr/bin/env python3
"""
Falcon Mission Control Dashboard
A zero-dependency local web dashboard to launch, monitor, and manage
QGroundControl, Gazebo, MAVROS, ROS 2 nodes, and Conda/System Python processes.
"""

import json
import os
import signal
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

CONFIG_PATH = Path(__file__).resolve().parent / "dashboard_config.json"
WORKSPACE_DIR = Path(__file__).resolve().parent
RECORD_SCRIPT = WORKSPACE_DIR / "record.sh"
RECORD_PID_FILE = Path("/tmp/ffmpeg_record.pid")
RECORDINGS_DIR = Path.home() / "Videos" / "Screencasts"
MAX_LOG_LINES = 500


class ProcessManager:
    def __init__(self, config_path: Path):
        self.config_path = config_path
        self.lock = threading.Lock()
        self.processes = {}  # id -> subprocess.Popen
        self.logs = {}       # id -> deque of str
        self.meta = {}       # id -> dict (start_time, returncode, status)
        self.config = self._load_config()
        for svc in self.config.get("services", []):
            sid = svc["id"]
            self.logs[sid] = deque(maxlen=MAX_LOG_LINES)
            self.meta[sid] = {"status": "stopped", "pid": None, "start_time": None, "returncode": None}

    def _load_config(self) -> dict:
        with open(self.config_path, "r", encoding="utf-8") as f:
            return json.load(f)

    def reload_config(self):
        new_config = self._load_config()
        with self.lock:
            self.config = new_config
            for svc in new_config.get("services", []):
                sid = svc["id"]
                if sid not in self.logs:
                    self.logs[sid] = deque(maxlen=MAX_LOG_LINES)
                if sid not in self.meta:
                    self.meta[sid] = {"status": "stopped", "pid": None, "start_time": None, "returncode": None}

    def save_config(self, new_config: dict):
        with self.lock:
            self.config = new_config
            with open(self.config_path, "w", encoding="utf-8") as f:
                json.dump(new_config, f, indent=2)
            for svc in new_config.get("services", []):
                sid = svc["id"]
                if sid not in self.logs:
                    self.logs[sid] = deque(maxlen=MAX_LOG_LINES)
                if sid not in self.meta:
                    self.meta[sid] = {"status": "stopped", "pid": None, "start_time": None, "returncode": None}

    def _get_service(self, sid: str):
        for svc in self.config.get("services", []):
            if svc["id"] == sid:
                return svc
        return None

    def _stream_output(self, sid: str, proc: subprocess.Popen):
        try:
            for line in iter(proc.stdout.readline, ""):
                if not line:
                    break
                ts = time.strftime("%H:%M:%S")
                self.logs[sid].append(f"[{ts}] {line.rstrip()}")
        except Exception as e:
            self.logs[sid].append(f"[dashboard] Log reader error: {e}")
        finally:
            rc = proc.wait()
            with self.lock:
                if self.processes.get(sid) is proc:
                    self.meta[sid]["status"] = "stopped" if rc == 0 else "exited"
                    self.meta[sid]["returncode"] = rc
                    self.meta[sid]["pid"] = None
            ts = time.strftime("%H:%M:%S")
            self.logs[sid].append(f"[{ts}] [dashboard] Process exited with code {rc}")

    def start_service(self, sid: str) -> tuple[bool, str]:
        with self.lock:
            svc = self._get_service(sid)
            if not svc:
                return False, f"Unknown service: {sid}"
            proc = self.processes.get(sid)
            if proc and proc.poll() is None:
                return False, f"{svc['name']} is already running (PID {proc.pid})"

            cmd = svc["command"].replace("${WORKSPACE}", str(WORKSPACE_DIR))
            cwd = str(WORKSPACE_DIR)
            self.logs[sid].append(f"[{time.strftime('%H:%M:%S')}] [dashboard] Starting: {cmd}")

            proc = subprocess.Popen(
                ["bash", "-lc", cmd],
                cwd=cwd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                preexec_fn=os.setsid,
            )
            self.processes[sid] = proc
            self.meta[sid] = {
                "status": "running",
                "pid": proc.pid,
                "start_time": time.time(),
                "returncode": None,
            }
            t = threading.Thread(target=self._stream_output, args=(sid, proc), daemon=True)
            t.start()
            return True, f"Started {svc['name']} (PID {proc.pid})"

    def stop_service(self, sid: str) -> tuple[bool, str]:
        with self.lock:
            proc = self.processes.get(sid)
            if not proc or proc.poll() is not None:
                self.meta[sid]["status"] = "stopped"
                self.meta[sid]["pid"] = None
                return True, "Already stopped"
            pid = proc.pid
            self.logs[sid].append(f"[{time.strftime('%H:%M:%S')}] [dashboard] Stopping PID {pid}...")
            try:
                os.killpg(os.getpgid(pid), signal.SIGTERM)
            except ProcessLookupError:
                pass

        # Wait briefly outside lock, then SIGKILL if needed
        for _ in range(20):
            if proc.poll() is not None:
                break
            time.sleep(0.1)
        if proc.poll() is None:
            try:
                os.killpg(os.getpgid(pid), signal.SIGKILL)
            except ProcessLookupError:
                pass

        with self.lock:
            svc = self._get_service(sid)
            self.meta[sid]["status"] = "stopped"
            self.meta[sid]["pid"] = None

        if svc and svc.get("kill_pattern"):
            subprocess.run(["pkill", "-9", "-f", svc["kill_pattern"]], check=False)
        return True, f"Stopped PID {pid}"

    def start_all(self):
        self.start_sequence(None)

    def start_sequence(self, seq_id: str | None):
        sequences = self.config.get("sequences", {})
        if seq_id and seq_id in sequences:
            target_ids = sequences[seq_id].get("services", [])
        else:
            target_ids = [s["id"] for s in self.config.get("services", [])]

        def _runner():
            for sid in target_ids:
                svc = self._get_service(sid)
                if not svc:
                    continue
                ok, _ = self.start_service(sid)
                delay = float(svc.get("startup_delay", 1.0))
                if ok and delay > 0:
                    time.sleep(delay)
        threading.Thread(target=_runner, daemon=True).start()

    def stop_all(self):
        for svc in reversed(self.config.get("services", [])):
            self.stop_service(svc["id"])

    def clear_logs(self, sid: str):
        if sid in self.logs:
            self.logs[sid].clear()

    def get_status(self) -> dict:
        with self.lock:
            services_out = []
            for svc in self.config.get("services", []):
                sid = svc["id"]
                m = dict(self.meta.get(sid, {}))
                proc = self.processes.get(sid)
                if proc and proc.poll() is None:
                    m["status"] = "running"
                    m["pid"] = proc.pid
                    m["uptime"] = int(time.time() - (m.get("start_time") or time.time()))
                else:
                    if m.get("status") == "running":
                        m["status"] = "stopped"
                    m["uptime"] = 0
                services_out.append({
                    **svc,
                    **m,
                })
            return {
                "services": services_out,
                "sequences": self.config.get("sequences", {}),
                "recording": self.is_recording(),
            }

    def is_recording(self) -> bool:
        if not RECORD_PID_FILE.exists():
            return False
        try:
            pid = int(RECORD_PID_FILE.read_text().strip())
            os.kill(pid, 0)
            return True
        except Exception:
            return False

    def toggle_recording(self) -> tuple[bool, str]:
        if not RECORD_SCRIPT.exists():
            return False, f"Record script not found: {RECORD_SCRIPT}"
        res = subprocess.run(["bash", str(RECORD_SCRIPT)], capture_output=True, text=True)
        return res.returncode == 0, (res.stdout or res.stderr).strip()

    def list_recordings(self) -> list[dict]:
        if not RECORDINGS_DIR.exists():
            return []
        files = sorted(RECORDINGS_DIR.glob("*.mp4"), key=lambda p: p.stat().st_mtime, reverse=True)
        return [
            {
                "name": f.name,
                "size_mb": round(f.stat().st_size / (1024 * 1024), 2),
                "mtime": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(f.stat().st_mtime)),
            }
            for f in files[:30]
        ]

    def get_logs(self, sid: str) -> list[str]:
        if sid not in self.logs:
            return []
        return list(self.logs[sid])


HTML_PAGE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>Falcon Mission Control</title>
<style>
  :root {
    --bg: #0b0f17;
    --panel: #131a26;
    --panel-2: #1a2333;
    --border: #263248;
    --text: #e6edf7;
    --muted: #8b9bb4;
    --accent: #38bdf8;
    --green: #22c55e;
    --red: #ef4444;
    --amber: #f59e0b;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0;
    font-family: Inter, ui-sans-serif, system-ui, -apple-system, Segoe UI, Roboto, sans-serif;
    background: var(--bg);
    color: var(--text);
  }
  header {
    display: flex;
    align-items: center;
    justify-content: space-between;
    padding: 16px 24px;
    border-bottom: 1px solid var(--border);
    background: var(--panel);
    position: sticky;
    top: 0;
    z-index: 10;
  }
  .title { display: flex; align-items: center; gap: 12px; }
  .title h1 { margin: 0; font-size: 18px; font-weight: 600; }
  .badge {
    font-size: 11px;
    padding: 3px 8px;
    border-radius: 999px;
    background: var(--panel-2);
    border: 1px solid var(--border);
    color: var(--muted);
  }
  .actions { display: flex; gap: 10px; }
  button {
    cursor: pointer;
    border: 1px solid var(--border);
    background: var(--panel-2);
    color: var(--text);
    padding: 8px 14px;
    border-radius: 8px;
    font-size: 13px;
    font-weight: 500;
    transition: 0.15s ease;
  }
  button:hover { border-color: var(--accent); }
  button.primary { background: #0284c7; border-color: #0284c7; }
  button.primary:hover { background: #0369a1; }
  button.danger { background: #b91c1c; border-color: #b91c1c; }
  button.danger:hover { background: #991b1b; }
  button.sm { padding: 5px 10px; font-size: 12px; }

  .container {
    display: grid;
    grid-template-columns: 440px 1fr;
    gap: 16px;
    padding: 16px 24px;
    height: calc(100vh - 65px);
  }
  .sidebar {
    display: flex;
    flex-direction: column;
    gap: 10px;
    overflow: hidden;
  }
  .filter-tabs {
    display: flex;
    gap: 6px;
    flex-wrap: wrap;
  }
  .filter-tab {
    padding: 5px 10px;
    font-size: 12px;
    border-radius: 999px;
    background: var(--panel);
    border: 1px solid var(--border);
    color: var(--muted);
  }
  .filter-tab.active {
    background: #0284c7;
    border-color: #0284c7;
    color: #fff;
  }
  .cards {
    display: flex;
    flex-direction: column;
    gap: 10px;
    overflow-y: auto;
    padding-right: 4px;
    flex: 1;
  }
  .card {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 12px 14px;
    cursor: pointer;
    transition: border-color 0.15s ease;
  }
  .card.selected { border-color: var(--accent); background: #162032; }
  .card-top {
    display: flex;
    justify-content: space-between;
    align-items: center;
    margin-bottom: 6px;
  }
  .card-title { font-weight: 600; font-size: 14px; }
  .status-pill {
    font-size: 11px;
    font-weight: 600;
    padding: 2px 8px;
    border-radius: 999px;
    text-transform: uppercase;
  }
  .status-running { background: rgba(34,197,94,0.15); color: var(--green); border: 1px solid rgba(34,197,94,0.4); }
  .status-stopped { background: rgba(139,155,180,0.12); color: var(--muted); border: 1px solid var(--border); }
  .status-exited { background: rgba(239,68,68,0.15); color: var(--red); border: 1px solid rgba(239,68,68,0.4); }
  .card-desc { font-size: 12px; color: var(--muted); margin-bottom: 10px; }
  .card-bottom {
    display: flex;
    justify-content: space-between;
    align-items: center;
  }
  .card-btns { display: flex; gap: 6px; }

  .log-panel {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 10px;
    display: flex;
    flex-direction: column;
    overflow: hidden;
  }
  .log-header {
    display: flex;
    justify-content: space-between;
    align-items: center;
    padding: 12px 16px;
    border-bottom: 1px solid var(--border);
    background: var(--panel-2);
  }
  .log-cmd {
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    font-size: 12px;
    color: var(--accent);
    padding: 8px 16px;
    border-bottom: 1px solid var(--border);
    background: #0d131d;
    white-space: nowrap;
    overflow-x: auto;
  }
  .log-body {
    flex: 1;
    padding: 12px 16px;
    overflow-y: auto;
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    font-size: 12px;
    line-height: 1.5;
    white-space: pre-wrap;
    word-break: break-word;
    color: #cbd5e1;
  }
</style>
</head>
<body>
  <header>
    <div class="title">
      <h1>Falcon Mission Control</h1>
      <span class="badge" id="summary-badge">0 / 0 running</span>
    </div>
    <div class="actions">
      <select id="seq-select" style="background:var(--panel-2);color:var(--text);border:1px solid var(--border);border-radius:8px;padding:7px 10px;font-size:13px;"></select>
      <button class="primary" onclick="runSelectedSequence()">Run Sequence</button>
      <button class="danger" onclick="apiPost('/api/stop_all')">Stop All</button>
      <button id="record-btn" onclick="toggleRecord()">Start Record</button>
      <button onclick="openRecordings()">Recordings</button>
      <button onclick="openConfigModal()">Edit Config</button>
      <button onclick="apiPost('/api/reload_config')">Reload Config</button>
    </div>
  </header>

  <div id="cfg-modal" style="display:none;position:fixed;inset:0;background:rgba(0,0,0,0.75);z-index:50;align-items:center;justify-content:center;">
    <div style="background:var(--panel);border:1px solid var(--border);border-radius:12px;width:760px;max-width:95vw;max-height:90vh;display:flex;flex-direction:column;overflow:hidden;">
      <div style="display:flex;justify-content:space-between;align-items:center;padding:14px 18px;border-bottom:1px solid var(--border);background:var(--panel-2);">
        <strong>Configure Services &amp; Sequences</strong>
        <div style="display:flex;gap:8px;">
          <button class="primary sm" onclick="saveConfigModal()">Save &amp; Reload</button>
          <button class="sm" onclick="closeConfigModal()">Close</button>
        </div>
      </div>
      <div style="padding:16px;overflow-y:auto;display:flex;flex-direction:column;gap:16px;">
        <div style="border:1px solid var(--border);border-radius:10px;padding:14px;background:var(--panel-2);">
          <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:10px;">
            <strong>Service Editor</strong>
            <select id="cfg-svc-select" onchange="loadServiceIntoForm()" style="background:var(--panel);color:var(--text);border:1px solid var(--border);border-radius:6px;padding:5px 8px;font-size:12px;"></select>
          </div>
          <div style="display:grid;grid-template-columns:1fr 1fr;gap:10px;font-size:12px;">
            <label>Name<input id="cfg-svc-name" style="width:100%;margin-top:4px;padding:6px 8px;background:var(--panel);color:var(--text);border:1px solid var(--border);border-radius:6px;"></label>
            <label>Environment
              <select id="cfg-svc-env" style="width:100%;margin-top:4px;padding:6px 8px;background:var(--panel);color:var(--text);border:1px solid var(--border);border-radius:6px;">
                <option value="Conda + ROS2">Conda + ROS2</option>
                <option value="System Python + ROS2">System Python + ROS2</option>
                <option value="ROS2">ROS2</option>
                <option value="System + PX4">System + PX4</option>
                <option value="System">System</option>
                <option value="AppImage">AppImage</option>
              </select>
            </label>
            <label>Description<input id="cfg-svc-desc" style="width:100%;margin-top:4px;padding:6px 8px;background:var(--panel);color:var(--text);border:1px solid var(--border);border-radius:6px;"></label>
            <div style="display:grid;grid-template-columns:1fr 1fr;gap:8px;">
              <label>Delay (s)<input id="cfg-svc-delay" type="number" step="0.5" style="width:100%;margin-top:4px;padding:6px 8px;background:var(--panel);color:var(--text);border:1px solid var(--border);border-radius:6px;"></label>
              <label>Kill Pattern<input id="cfg-svc-kill" placeholder="optional" style="width:100%;margin-top:4px;padding:6px 8px;background:var(--panel);color:var(--text);border:1px solid var(--border);border-radius:6px;"></label>
            </div>
          </div>
          <label style="display:block;margin-top:10px;font-size:12px;">Command
            <input id="cfg-svc-cmd" style="width:100%;margin-top:4px;padding:6px 8px;font-family:monospace;background:var(--panel);color:var(--accent);border:1px solid var(--border);border-radius:6px;">
          </label>
          <div style="margin-top:10px;display:flex;justify-content:flex-end;">
            <button class="sm" onclick="applyServiceForm()">Apply Service Changes</button>
          </div>
        </div>

        <div style="border:1px solid var(--border);border-radius:10px;padding:14px;background:var(--panel-2);">
          <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:10px;">
            <strong>Sequence / Category Membership</strong>
            <select id="cfg-seq-select" onchange="loadSequenceIntoForm()" style="background:var(--panel);color:var(--text);border:1px solid var(--border);border-radius:6px;padding:5px 8px;font-size:12px;"></select>
          </div>
          <div id="cfg-seq-checks" style="display:grid;grid-template-columns:1fr 1fr;gap:6px;font-size:12px;"></div>
        </div>
      </div>
    </div>
  </div>

  <div id="rec-modal" style="display:none;position:fixed;inset:0;background:rgba(0,0,0,0.75);z-index:50;align-items:center;justify-content:center;">
    <div style="background:var(--panel);border:1px solid var(--border);border-radius:12px;width:860px;max-width:95vw;max-height:90vh;display:flex;flex-direction:column;overflow:hidden;">
      <div style="display:flex;justify-content:space-between;align-items:center;padding:14px 18px;border-bottom:1px solid var(--border);background:var(--panel-2);">
        <strong>Recorded Videos (~/Videos/Screencasts)</strong>
        <button class="sm" onclick="closeRecordings()">Close</button>
      </div>
      <div style="display:grid;grid-template-columns:280px 1fr;height:480px;">
        <div id="rec-list" style="border-right:1px solid var(--border);overflow-y:auto;padding:10px;display:flex;flex-direction:column;gap:6px;"></div>
        <div style="padding:14px;display:flex;align-items:center;justify-content:center;background:#070a10;">
          <video id="rec-player" controls style="max-width:100%;max-height:100%;border-radius:8px;display:none;"></video>
          <span id="rec-empty" style="color:var(--muted);font-size:13px;">Select a recording on the left to play</span>
        </div>
      </div>
    </div>
  </div>

  <div class="container">
    <div class="sidebar">
      <div class="filter-tabs" id="filter-tabs"></div>
      <div class="cards" id="cards"></div>
    </div>
    <div class="log-panel">
      <div class="log-header">
        <div>
          <strong id="log-title">Select a service</strong>
          <span class="badge" id="log-env" style="margin-left:8px;">-</span>
        </div>
        <div style="display:flex; gap:8px;">
          <button class="sm" onclick="clearSelectedLogs()">Clear Logs</button>
        </div>
      </div>
      <div class="log-cmd" id="log-cmd">Command will appear here</div>
      <div class="log-body" id="log-body">Click any service card on the left to view its live output.</div>
    </div>
  </div>

<script>
let services = [];
let sequences = {};
let activeFilter = 'all';
let selectedId = null;

async function apiPost(url) {
  await fetch(url, { method: 'POST' });
  await refresh();
}

async function runSelectedSequence() {
  const seqId = document.getElementById('seq-select').value;
  await apiPost(`/api/sequence/${seqId}`);
}

async function toggleRecord() {
  await apiPost('/api/record/toggle');
}

async function openRecordings() {
  const modal = document.getElementById('rec-modal');
  modal.style.display = 'flex';
  const res = await fetch('/api/recordings');
  const data = await res.json();
  const listEl = document.getElementById('rec-list');
  listEl.innerHTML = '';
  for (const f of (data.files || [])) {
    const btn = document.createElement('button');
    btn.style.textAlign = 'left';
    btn.innerHTML = `<div style="font-size:12px;font-weight:600;">${f.name}</div><div style="font-size:11px;color:var(--muted);">${f.size_mb} MB • ${f.mtime}</div>`;
    btn.onclick = () => {
      const player = document.getElementById('rec-player');
      document.getElementById('rec-empty').style.display = 'none';
      player.style.display = 'block';
      player.src = `/recordings/${encodeURIComponent(f.name)}`;
      player.play();
    };
    listEl.appendChild(btn);
  }
  if ((data.files || []).length === 0) {
    listEl.innerHTML = '<div style="color:var(--muted);font-size:12px;padding:8px;">No recordings found yet.</div>';
  }
}

let cfgDraft = null;

async function openConfigModal() {
  const res = await fetch('/api/config');
  cfgDraft = await res.json();

  const svcSel = document.getElementById('cfg-svc-select');
  svcSel.innerHTML = '';
  for (const s of (cfgDraft.services || [])) {
    const o = document.createElement('option');
    o.value = s.id;
    o.textContent = s.name;
    svcSel.appendChild(o);
  }
  loadServiceIntoForm();

  const seqSel = document.getElementById('cfg-seq-select');
  seqSel.innerHTML = '';
  for (const [id, seq] of Object.entries(cfgDraft.sequences || {})) {
    const o = document.createElement('option');
    o.value = id;
    o.textContent = seq.name;
    seqSel.appendChild(o);
  }
  loadSequenceIntoForm();

  document.getElementById('cfg-modal').style.display = 'flex';
}

function closeConfigModal() {
  document.getElementById('cfg-modal').style.display = 'none';
}

function loadServiceIntoForm() {
  const sid = document.getElementById('cfg-svc-select').value;
  const svc = (cfgDraft.services || []).find(s => s.id === sid);
  if (!svc) return;
  document.getElementById('cfg-svc-name').value = svc.name || '';
  document.getElementById('cfg-svc-env').value = svc.env || 'ROS2';
  document.getElementById('cfg-svc-desc').value = svc.description || '';
  document.getElementById('cfg-svc-delay').value = svc.startup_delay ?? 1.0;
  document.getElementById('cfg-svc-kill').value = svc.kill_pattern || '';
  document.getElementById('cfg-svc-cmd').value = svc.command || '';
}

function applyServiceForm() {
  const sid = document.getElementById('cfg-svc-select').value;
  const svc = (cfgDraft.services || []).find(s => s.id === sid);
  if (!svc) return;
  svc.name = document.getElementById('cfg-svc-name').value;
  svc.env = document.getElementById('cfg-svc-env').value;
  svc.description = document.getElementById('cfg-svc-desc').value;
  svc.startup_delay = parseFloat(document.getElementById('cfg-svc-delay').value) || 0;
  const kp = document.getElementById('cfg-svc-kill').value.trim();
  if (kp) svc.kill_pattern = kp; else delete svc.kill_pattern;
  svc.command = document.getElementById('cfg-svc-cmd').value;
}

function loadSequenceIntoForm() {
  const seqId = document.getElementById('cfg-seq-select').value;
  const seq = (cfgDraft.sequences || {})[seqId];
  const container = document.getElementById('cfg-seq-checks');
  container.innerHTML = '';
  if (!seq) return;
  const active = new Set(seq.services || []);
  for (const s of (cfgDraft.services || [])) {
    const lbl = document.createElement('label');
    lbl.style.display = 'flex';
    lbl.style.alignItems = 'center';
    lbl.style.gap = '6px';
    const cb = document.createElement('input');
    cb.type = 'checkbox';
    cb.checked = active.has(s.id);
    cb.onchange = () => {
      if (cb.checked) {
        if (!seq.services.includes(s.id)) seq.services.push(s.id);
      } else {
        seq.services = seq.services.filter(x => x !== s.id);
      }
    };
    lbl.appendChild(cb);
    lbl.appendChild(document.createTextNode(s.name));
    container.appendChild(lbl);
  }
}

async function saveConfigModal() {
  applyServiceForm();
  await fetch('/api/config', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(cfgDraft)
  });
  closeConfigModal();
  await refresh();
}

function closeRecordings() {
  const player = document.getElementById('rec-player');
  player.pause();
  document.getElementById('rec-modal').style.display = 'none';
}

async function clearSelectedLogs() {
  if (!selectedId) return;
  await fetch(`/api/logs/${selectedId}/clear`, { method: 'POST' });
  await refreshLogs();
}

function formatUptime(sec) {
  if (!sec) return '';
  const m = Math.floor(sec / 60);
  const s = sec % 60;
  return m > 0 ? `${m}m ${s}s` : `${s}s`;
}

async function refresh() {
  const res = await fetch('/api/status');
  const data = await res.json();
  services = data.services || [];
  sequences = data.sequences || {};
  if (!selectedId && services.length > 0) {
    selectedId = services[0].id;
  }

  const tabsEl = document.getElementById('filter-tabs');
  tabsEl.innerHTML = '';
  const tabDefs = [{ id: 'all', name: 'All' }];
  for (const [id, seq] of Object.entries(sequences)) {
    tabDefs.push({ id, name: seq.name });
  }
  for (const t of tabDefs) {
    const btn = document.createElement('button');
    btn.className = 'filter-tab' + (activeFilter === t.id ? ' active' : '');
    btn.textContent = t.name;
    btn.onclick = () => {
      activeFilter = t.id;
      if (t.id !== 'all') {
        document.getElementById('seq-select').value = t.id;
      }
      refresh();
    };
    tabsEl.appendChild(btn);
  }

  const allowedIds = activeFilter !== 'all' && sequences[activeFilter]
    ? new Set(sequences[activeFilter].services || [])
    : null;
  const visibleServices = allowedIds
    ? services.filter(s => allowedIds.has(s.id))
    : services;

  const runningCount = services.filter(s => s.status === 'running').length;
  document.getElementById('summary-badge').textContent = `${runningCount} / ${services.length} running`;

  const seqSelect = document.getElementById('seq-select');
  if (seqSelect.options.length === 0 && data.sequences) {
    for (const [id, seq] of Object.entries(data.sequences)) {
      const opt = document.createElement('option');
      opt.value = id;
      opt.textContent = seq.name;
      seqSelect.appendChild(opt);
    }
  }

  const recBtn = document.getElementById('record-btn');
  if (data.recording) {
    recBtn.textContent = 'Stop Record';
    recBtn.className = 'danger';
  } else {
    recBtn.textContent = 'Start Record';
    recBtn.className = '';
  }

  const cardsEl = document.getElementById('cards');
  cardsEl.innerHTML = '';
  for (const s of visibleServices) {
    const card = document.createElement('div');
    card.className = 'card' + (s.id === selectedId ? ' selected' : '');
    card.onclick = () => { selectedId = s.id; refresh(); };

    const statusClass = s.status === 'running' ? 'status-running' : (s.status === 'exited' ? 'status-exited' : 'status-stopped');
    const metaText = s.status === 'running' ? `PID ${s.pid} • ${formatUptime(s.uptime)}` : s.env;

    card.innerHTML = `
      <div class="card-top">
        <span class="card-title">${s.name}</span>
        <span class="status-pill ${statusClass}">${s.status}</span>
      </div>
      <div class="card-desc">${s.description}</div>
      <div class="card-bottom">
        <span class="badge">${metaText}</span>
        <div class="card-btns" onclick="event.stopPropagation()">
          ${s.status === 'running'
            ? `<button class="sm danger" onclick="apiPost('/api/stop/${s.id}')">Stop</button>
               <button class="sm" onclick="apiPost('/api/restart/${s.id}')">Restart</button>`
            : `<button class="sm primary" onclick="apiPost('/api/start/${s.id}')">Start</button>`
          }
        </div>
      </div>
    `;
    cardsEl.appendChild(card);
  }

  const sel = services.find(s => s.id === selectedId);
  if (sel) {
    document.getElementById('log-title').textContent = sel.name;
    document.getElementById('log-env').textContent = sel.env;
    document.getElementById('log-cmd').textContent = sel.command;
  }
  await refreshLogs();
}

async function refreshLogs() {
  if (!selectedId) return;
  const res = await fetch(`/api/logs/${selectedId}`);
  const data = await res.json();
  const logEl = document.getElementById('log-body');
  const atBottom = logEl.scrollHeight - logEl.scrollTop <= logEl.clientHeight + 40;
  logEl.textContent = (data.lines || []).join('\n') || '(no output yet)';
  if (atBottom) {
    logEl.scrollTop = logEl.scrollHeight;
  }
}

refresh();
setInterval(refresh, 1500);
</script>
</body>
</html>
"""


def make_handler(pm: ProcessManager):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass  # silence HTTP access logs

        def _send_json(self, code: int, payload: dict):
            body = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = urlparse(self.path).path
            if path == "/":
                body = HTML_PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif path == "/api/status":
                self._send_json(200, pm.get_status())
            elif path == "/api/config":
                self._send_json(200, pm.config)
            elif path == "/api/recordings":
                self._send_json(200, {"files": pm.list_recordings()})
            elif path.startswith("/recordings/"):
                fname = Path(path.split("/recordings/", 1)[1]).name
                fpath = RECORDINGS_DIR / fname
                if not fpath.exists() or not fpath.is_file():
                    self._send_json(404, {"error": "Recording not found"})
                    return
                data = fpath.read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "video/mp4")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                try:
                    self.wfile.write(data)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            elif path.startswith("/api/logs/"):
                sid = path.split("/")[3]
                self._send_json(200, {"lines": pm.get_logs(sid)})
            else:
                self._send_json(404, {"error": "Not found"})

        def do_POST(self):
            path = urlparse(self.path).path
            if path == "/api/start_all":
                pm.start_all()
                self._send_json(200, {"ok": True})
            elif path == "/api/reload_config":
                pm.reload_config()
                self._send_json(200, {"ok": True})
            elif path == "/api/config":
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length).decode("utf-8")
                new_cfg = json.loads(raw)
                pm.save_config(new_cfg)
                self._send_json(200, {"ok": True})
            elif path.startswith("/api/sequence/"):
                seq_id = path.split("/api/sequence/", 1)[1]
                pm.start_sequence(seq_id)
                self._send_json(200, {"ok": True})
            elif path == "/api/record/toggle":
                ok, msg = pm.toggle_recording()
                self._send_json(200 if ok else 400, {"ok": ok, "message": msg})
            elif path == "/api/stop_all":
                pm.stop_all()
                self._send_json(200, {"ok": True})
            elif path.startswith("/api/start/"):
                sid = path.split("/")[3]
                ok, msg = pm.start_service(sid)
                self._send_json(200 if ok else 400, {"ok": ok, "message": msg})
            elif path.startswith("/api/stop/"):
                sid = path.split("/")[3]
                ok, msg = pm.stop_service(sid)
                self._send_json(200 if ok else 400, {"ok": ok, "message": msg})
            elif path.startswith("/api/restart/"):
                sid = path.split("/")[3]
                pm.stop_service(sid)
                ok, msg = pm.start_service(sid)
                self._send_json(200 if ok else 400, {"ok": ok, "message": msg})
            elif path.startswith("/api/logs/") and path.endswith("/clear"):
                sid = path.split("/")[3]
                pm.clear_logs(sid)
                self._send_json(200, {"ok": True})
            else:
                self._send_json(404, {"error": "Not found"})

    return Handler


def main():
    pm = ProcessManager(CONFIG_PATH)
    port = int(pm.config.get("port", 8080))
    server = ThreadingHTTPServer(("127.0.0.1", port), make_handler(pm))
    print(f"Falcon Mission Control running at http://127.0.0.1:{port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down all managed processes...")
        pm.stop_all()
        server.server_close()


if __name__ == "__main__":
    main()
