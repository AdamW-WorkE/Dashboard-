"""
web_server_node.py
==================
Bridges ROS2 topics to a browser via WebSocket.

The threading model is the most important thing to understand here.
ROS2's rclpy.spin() blocks the calling thread — it runs an event loop
that processes incoming messages and calls your callbacks. FastAPI/uvicorn
also runs its own async event loop. These two loops cannot share a thread,
so we run them in separate threads and connect them with a thread-safe queue.

Thread 1 (main thread): rclpy.spin() — processes ROS2 callbacks
Thread 2 (uvicorn thread): FastAPI + WebSocket server

Data flows like this:
  ROS2 callback (Thread 1) → puts message into Queue → WebSocket handler
  (Thread 2) reads from Queue → sends to browser

Commands flow in reverse:
  Browser → WebSocket → FastAPI handler (Thread 2) → publishes to ROS2
  topic (thread-safe via rclpy)

Camera topics:
  /front/annotated/compressed    — JPEG annotated frames from front camera
  /back/annotated/compressed     — JPEG annotated frames from back camera
  /external/annotated/compressed — JPEG annotated frames from external camera
  /front/detections   — detection JSON from front camera inference
  /back/detections    — detection JSON from back camera inference
  /external/detections — detection JSON from external camera inference

Alert review endpoints:
  GET /api/alerts              — list recent alerts from SQLite DB
  GET /api/clips/{filename}    — serve MP4 clip (converts from AVI on first request)
  GET /api/clips/{filename}/download — same but forces browser download
"""

import asyncio
import base64
import json
import os
import queue
import subprocess
import threading
import time
import urllib.request
import urllib.error

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse, FileResponse, JSONResponse
from b2w_common.alert_db import get_alerts as db_get_alerts, update_mp4_path, get_alert_by_clip


# ── Paths ─────────────────────────────────────────────────────────────────────
_CLIPS_DIR = os.path.join(os.path.expanduser('~'), 'b2w_patrol', 'clips')

# ── BMS bridge URL ────────────────────────────────────────────────────────────
BMS_BRIDGE_URL  = 'http://192.168.123.165:9090/bms'
BMS_POLL_INTERVAL = 5.0   # seconds between polls

# ── Sender pacing ─────────────────────────────────────────────────────────────
# Minimum seconds between WebSocket sends. Caps the effective stream rate at
# ~30 fps total across all cameras, preventing back-to-back burst sends that
# overwhelm the browser's receive buffer and cause freeze-then-catch-up lag.
_SEND_INTERVAL = 0.033   # ~30 fps cap

# ── Shared state ──────────────────────────────────────────────────────────────
# Separate queues per camera so a slow front frame doesn't drop a back frame.
_front_queue:    queue.Queue = queue.Queue(maxsize=2)
_back_queue:     queue.Queue = queue.Queue(maxsize=2)
_external_queue: queue.Queue = queue.Queue(maxsize=2)
_bms_queue:      queue.Queue = queue.Queue(maxsize=2)
_connected_clients: set = set()
_clients_lock = threading.Lock()

# Lock to prevent concurrent ffmpeg conversions of the same file
_conversion_locks: dict = {}
_conversion_locks_mutex = threading.Lock()


def _enqueue(q: queue.Queue, payload: str):
    """Drop oldest entry and insert new one if queue is full."""
    try:
        q.put_nowait(payload)
    except queue.Full:
        try:
            q.get_nowait()
            q.put_nowait(payload)
        except queue.Empty:
            pass


class WebServerNode(Node):
    def __init__(self):
        super().__init__('web_server_node')

        # ── Parameters ────────────────────────────────────────────────────────
        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 8000)

        self._host = self.get_parameter('host').value
        self._port = self.get_parameter('port').value

        # ── Subscribers — front camera ────────────────────────────────────────
        self.create_subscription(
            CompressedImage, '/front/annotated/compressed',
            lambda msg: self._image_callback(msg, 'front'), 10
        )
        self.create_subscription(
            String, '/front/detections',
            lambda msg: self._detections_callback(msg, 'front'), 10
        )

        # ── Subscribers — back camera ─────────────────────────────────────────
        self.create_subscription(
            CompressedImage, '/back/annotated/compressed',
            lambda msg: self._image_callback(msg, 'back'), 10
        )
        self.create_subscription(
            String, '/back/detections',
            lambda msg: self._detections_callback(msg, 'back'), 10
        )

        # ── Subscribers — external / CCTV camera ──────────────────────────────
        self.create_subscription(
            CompressedImage, '/external/annotated/compressed',
            lambda msg: self._image_callback(msg, 'external'), 10
        )
        self.create_subscription(
            String, '/external/detections',
            lambda msg: self._detections_callback(msg, 'external'), 10
        )

        # ── Publisher for teleop commands ─────────────────────────────────────
        self._cmd_pub = self.create_publisher(String, '/web_commands', 10)

        # ── BMS poller thread ─────────────────────────────────────────────────
        self._bms_stop = threading.Event()
        self._bms_thread = threading.Thread(target=self._bms_poll_loop, daemon=True)
        self._bms_thread.start()

        self.get_logger().info(
            f'Web server node ready — dashboard at http://{self._host}:{self._port}'
        )

    def _bms_poll_loop(self):
        """
        Polls the robot's bms_bridge HTTP endpoint at BMS_POLL_INTERVAL.
        On success, enqueues a WebSocket payload of type 'bms'.
        On failure, enqueues a 'bms_offline' payload so the dashboard
        can show a disconnected state rather than stale data.
        """
        while not self._bms_stop.is_set():
            try:
                with urllib.request.urlopen(BMS_BRIDGE_URL, timeout=3) as resp:
                    data = json.loads(resp.read().decode())
                payload = json.dumps({'type': 'bms', 'data': data})
                self.get_logger().debug('BMS data received.')
            except Exception:
                payload = json.dumps({'type': 'bms_offline'})
            _enqueue(_bms_queue, payload)
            self._bms_stop.wait(BMS_POLL_INTERVAL)

    def destroy_node(self):
        self._bms_stop.set()
        super().destroy_node()

    def _image_callback(self, msg: CompressedImage, camera: str):
        # msg.data is already JPEG bytes — base64 encode directly.
        # No decode + re-encode needed.
        b64 = base64.b64encode(bytes(msg.data)).decode('utf-8')
        payload = json.dumps({'type': 'frame', 'camera': camera, 'data': b64})
        q = _front_queue if camera == 'front' else _back_queue if camera == 'back' else _external_queue
        _enqueue(q, payload)

    def _detections_callback(self, msg: String, camera: str):
        try:
            detections = json.loads(msg.data)
            payload = json.dumps({'type': 'detections', 'camera': camera, 'data': detections})
            q = _front_queue if camera == 'front' else _back_queue if camera == 'back' else _external_queue
            _enqueue(q, payload)
        except json.JSONDecodeError:
            self.get_logger().warn(f'Malformed detections JSON from {camera} camera.')

    def publish_command(self, command: dict):
        msg = String()
        msg.data = json.dumps(command)
        self._cmd_pub.publish(msg)


# ── FastAPI application ───────────────────────────────────────────────────────
app = FastAPI()
_node_ref: WebServerNode = None


# ── Clip conversion helper ────────────────────────────────────────────────────

def _ensure_mp4(avi_path: str) -> str | None:
    """
    Convert AVI to MP4 using H.264 encode for browser compatibility.
    Uses a per-file lock so concurrent requests for the same clip don't
    trigger duplicate ffmpeg processes.
    """
    mp4_path = os.path.splitext(avi_path)[0] + '.mp4'

    if os.path.exists(mp4_path):
        return mp4_path

    if not os.path.exists(avi_path):
        return None

    with _conversion_locks_mutex:
        if avi_path not in _conversion_locks:
            _conversion_locks[avi_path] = threading.Lock()
        lock = _conversion_locks[avi_path]

    with lock:
        if os.path.exists(mp4_path):
            return mp4_path

        try:
            result = subprocess.run(
                [
                    'ffmpeg', '-y',
                    '-i', avi_path,
                    '-c:v', 'libx264',
                    '-preset', 'fast',
                    '-crf', '23',
                    '-an',
                    mp4_path,
                ],
                capture_output=True,
                timeout=60,
            )
            if result.returncode != 0:
                return None
        except (subprocess.TimeoutExpired, FileNotFoundError):
            return None

    alert = get_alert_by_clip(avi_path)
    if alert:
        update_mp4_path(alert['id'], mp4_path)

    return mp4_path


# ── REST endpoints ────────────────────────────────────────────────────────────

@app.get('/api/alerts')
async def get_alerts(limit: int = 50):
    alerts = db_get_alerts(limit=limit)
    return JSONResponse(content=alerts)


@app.get('/api/clips/{filename}')
async def serve_clip(filename: str):
    base     = os.path.splitext(filename)[0]
    avi_path = os.path.join(_CLIPS_DIR, base + '.avi')
    loop     = asyncio.get_event_loop()
    mp4_path = await loop.run_in_executor(None, _ensure_mp4, avi_path)
    if mp4_path is None:
        return JSONResponse(
            status_code=404,
            content={'error': f'Clip not found or conversion failed: {filename}'}
        )
    return FileResponse(
        mp4_path,
        media_type='video/mp4',
        headers={'Accept-Ranges': 'bytes'},
    )


@app.get('/api/clips/{filename}/download')
async def download_clip(filename: str):
    base     = os.path.splitext(filename)[0]
    avi_path = os.path.join(_CLIPS_DIR, base + '.avi')
    loop     = asyncio.get_event_loop()
    mp4_path = await loop.run_in_executor(None, _ensure_mp4, avi_path)
    if mp4_path is None:
        return JSONResponse(
            status_code=404,
            content={'error': f'Clip not found or conversion failed: {filename}'}
        )
    return FileResponse(
        mp4_path,
        media_type='video/mp4',
        filename=os.path.basename(mp4_path),
        headers={
            'Content-Disposition': f'attachment; filename="{os.path.basename(mp4_path)}"',
            'Accept-Ranges': 'bytes',
        },
    )


# ── WebSocket ─────────────────────────────────────────────────────────────────

@app.get('/')
async def index():
    return HTMLResponse(DASHBOARD_HTML)


@app.websocket('/ws')
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()
    with _clients_lock:
        _connected_clients.add(websocket)
    try:
        await asyncio.gather(
            _sender(websocket),
            _receiver(websocket),
        )
    except WebSocketDisconnect:
        pass
    finally:
        with _clients_lock:
            _connected_clients.discard(websocket)


async def _sender(websocket: WebSocket):
    """
    Drain all queues in round-robin with consistent pacing.
    """
    last_send = 0.0
    while True:
        payload = None
        for q in (_front_queue, _back_queue, _external_queue, _bms_queue):
            try:
                payload = q.get_nowait()
                break
            except queue.Empty:
                continue

        if payload is None:
            await asyncio.sleep(0.01)
            continue

        now = asyncio.get_event_loop().time()
        elapsed = now - last_send
        if elapsed < _SEND_INTERVAL:
            await asyncio.sleep(_SEND_INTERVAL - elapsed)

        await websocket.send_text(payload)
        last_send = asyncio.get_event_loop().time()


async def _receiver(websocket: WebSocket):
    while True:
        data = await websocket.receive_text()
        try:
            command = json.loads(data)
            if _node_ref is not None:
                _node_ref.publish_command(command)
        except json.JSONDecodeError:
            pass


# ── Dashboard HTML ────────────────────────────────────────────────────────────
DASHBOARD_HTML = """
<!DOCTYPE html>
<html>
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>Work E Vision Detector</title>
  <style>
    * { margin: 0; padding: 0; box-sizing: border-box; }
    body {
      background: #0a0a0a;
      color: #e0e0e0;
      font-family: 'Segoe UI', sans-serif;
      display: flex;
      flex-direction: column;
      height: 100vh;
      overflow: hidden;
    }
    header {
      background: #141414;
      padding: 10px 24px;
      border-bottom: 1px solid #2a2a2a;
      display: flex;
      align-items: center;
      gap: 12px;
      flex-shrink: 0;
    }
    header h1 { font-size: 1.05rem; font-weight: 600; color: #fff; letter-spacing: 0.03em; }
    #status {
      margin-left: auto;
      font-size: 0.78rem;
      padding: 4px 10px;
      border-radius: 12px;
      background: #2a2a2a;
    }
    #status.connected    { background: #1a3a1a; color: #4caf50; }
    #status.disconnected { background: #3a1a1a; color: #f44336; }

    #tabs {
      display: flex;
      gap: 2px;
      background: #0a0a0a;
      padding: 0 24px;
      border-bottom: 1px solid #2a2a2a;
      flex-shrink: 0;
    }
    .tab {
      padding: 7px 18px;
      font-size: 0.82rem;
      cursor: pointer;
      color: #666;
      border-bottom: 2px solid transparent;
      transition: color 0.15s;
    }
    .tab:hover  { color: #ccc; }
    .tab.active { color: #fff; border-bottom-color: #4caf50; }

    #view-live,
    #view-alerts { display: none; flex: 1; overflow: hidden; }
    #view-live.visible,
    #view-alerts.visible { display: flex; }

    /* ── Live view layout ─────────────────────────────────────────────────── */
    #view-live.visible {
      display: grid;
      grid-template-columns: 1fr 300px;
      gap: 12px;
      padding: 12px;
      position: relative;
    }

    /* ── Alert banner ─────────────────────────────────────────────────────── */
    #alert-banner {
      display: none;
      position: absolute;
      top: 12px;
      left: 12px;
      right: 324px;
      z-index: 50;
      background: linear-gradient(135deg, #8b0000, #cc0000);
      border: 2px solid #ff3333;
      border-radius: 8px;
      padding: 12px 18px;
      box-shadow: 0 0 24px rgba(255,50,50,0.5), 0 4px 16px rgba(0,0,0,0.6);
      animation: pulse-border 1s ease-in-out infinite;
      pointer-events: none;
    }
    #alert-banner.visible { display: flex; align-items: center; gap: 14px; }
    @keyframes pulse-border {
      0%,100% { box-shadow: 0 0 16px rgba(255,50,50,0.4), 0 4px 16px rgba(0,0,0,0.6); }
      50%      { box-shadow: 0 0 40px rgba(255,50,50,0.9), 0 4px 16px rgba(0,0,0,0.6); }
    }
    #alert-icon { font-size: 1.8rem; flex-shrink: 0; animation: pulse-icon 1s ease-in-out infinite; }
    @keyframes pulse-icon {
      0%,100% { transform: scale(1);    opacity: 1; }
      50%      { transform: scale(1.2); opacity: 0.8; }
    }
    #alert-class { font-size: 1.2rem; font-weight: 800; color: #fff; text-transform: uppercase; letter-spacing: 0.08em; text-shadow: 0 0 12px rgba(255,100,100,0.8); }
    #alert-conf  { font-size: 0.78rem; color: #ffbbbb; margin-top: 3px; }
    #alert-cam   { font-size: 0.72rem; color: #ffaaaa; margin-top: 2px; text-transform: uppercase; letter-spacing: 0.05em; }

    /* ── Camera grid — 2 top, 1 bottom ───────────────────────────────────── */
    #camera-grid {
      display: grid;
      grid-template-rows: 1fr 1fr;
      grid-template-columns: 1fr;
      gap: 8px;
      min-height: 0;
    }
    #camera-row-top {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 8px;
      min-height: 0;
    }
    #camera-row-bottom {
      min-height: 0;
    }
    .cam-panel {
      background: #141414;
      border: 1px solid #2a2a2a;
      border-radius: 8px;
      display: flex;
      flex-direction: column;
      overflow: hidden;
      position: relative;
      min-height: 0;
    }
    .cam-label {
      position: absolute;
      top: 8px;
      left: 10px;
      font-size: 0.7rem;
      font-weight: 600;
      text-transform: uppercase;
      letter-spacing: 0.1em;
      padding: 2px 8px;
      border-radius: 4px;
      z-index: 10;
    }
    .cam-label.front    { background: rgba(0,188,212,0.25);  color: #00bcd4; border: 1px solid #00bcd4; }
    .cam-label.back     { background: rgba(255,160,0,0.2);   color: #ffa000; border: 1px solid #ffa000; }
    .cam-label.external { background: rgba(156,39,176,0.25); color: #ce93d8; border: 1px solid #ce93d8; }
    .cam-feed {
      width: 100%;
      height: 100%;
      object-fit: contain;
    }
    .cam-placeholder {
      width: 100%;
      height: 100%;
      display: flex;
      align-items: center;
      justify-content: center;
      color: #333;
      font-size: 0.82rem;
    }

    /* ── Side panel ──────────────────────────────────────────────────────── */
    #side-panel {
      display: flex;
      flex-direction: column;
      gap: 10px;
      min-height: 0;
      overflow-y: auto;
    }
    .card {
      background: #141414;
      border: 1px solid #2a2a2a;
      border-radius: 8px;
      padding: 12px;
      flex-shrink: 0;
    }
    .card h2 {
      font-size: 0.72rem;
      text-transform: uppercase;
      letter-spacing: 0.1em;
      color: #555;
      margin-bottom: 8px;
    }
    #detection-list {
      list-style: none;
      display: flex;
      flex-direction: column;
      gap: 4px;
      max-height: 160px;
      overflow-y: auto;
    }
    #detection-list li {
      display: flex;
      justify-content: space-between;
      align-items: center;
      font-size: 0.82rem;
      padding: 4px 0;
      border-bottom: 1px solid #1e1e1e;
      gap: 6px;
    }
    .det-cam { font-size: 0.65rem; padding: 1px 5px; border-radius: 3px; font-weight: 600; }
    .det-cam.front    { background: rgba(0,188,212,0.15);  color: #00bcd4; }
    .det-cam.back     { background: rgba(255,160,0,0.15);  color: #ffa000; }
    .det-cam.external { background: rgba(156,39,176,0.15); color: #ce93d8; }
    .conf { color: #4caf50; font-size: 0.78rem; }

    /* ── Robot status card ───────────────────────────────────────────────── */
    #robot-status-grid {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 8px;
    }
    .stat-block {
      background: #0f0f0f;
      border: 1px solid #222;
      border-radius: 6px;
      padding: 8px 10px;
    }
    .stat-block-label {
      font-size: 0.65rem;
      color: #555;
      text-transform: uppercase;
      letter-spacing: 0.08em;
      margin-bottom: 4px;
    }
    .stat-block-value {
      font-size: 1.1rem;
      font-weight: 700;
      color: #ddd;
    }
    .stat-block-value.good   { color: #4caf50; }
    .stat-block-value.warn   { color: #ffa000; }
    .stat-block-value.danger { color: #f44336; }
    .stat-block-sub {
      font-size: 0.68rem;
      color: #444;
      margin-top: 2px;
    }
    #bms-status-row {
      grid-column: 1 / -1;
      display: flex;
      align-items: center;
      gap: 8px;
      padding: 6px 10px;
      background: #0f0f0f;
      border: 1px solid #222;
      border-radius: 6px;
      font-size: 0.78rem;
    }
    #bms-status-dot {
      width: 8px; height: 8px;
      border-radius: 50%;
      background: #333;
      flex-shrink: 0;
    }
    #bms-status-dot.charging   { background: #4caf50; box-shadow: 0 0 6px #4caf50; }
    #bms-status-dot.discharging{ background: #ffa000; }
    #bms-status-dot.alarm      { background: #f44336; box-shadow: 0 0 6px #f44336; }
    #bms-offline-note {
      font-size: 0.72rem;
      color: #444;
      font-style: italic;
      grid-column: 1 / -1;
      text-align: center;
      padding: 4px 0;
    }

    /* ── Alert review ────────────────────────────────────────────────────── */
    #view-alerts {
      flex-direction: column;
      padding: 16px;
      gap: 12px;
      overflow-y: auto;
    }
    #alerts-header { display: flex; align-items: center; justify-content: space-between; }
    #alerts-header h2 { font-size: 0.9rem; color: #aaa; }
    #refresh-btn {
      font-size: 0.78rem; padding: 5px 12px;
      background: #1e1e1e; border: 1px solid #2a2a2a;
      color: #aaa; border-radius: 6px; cursor: pointer;
    }
    #refresh-btn:hover { background: #2a2a2a; color: #fff; }
    #alerts-table-wrap { overflow-x: auto; }
    table { width: 100%; border-collapse: collapse; font-size: 0.82rem; }
    th {
      text-align: left; padding: 8px 12px; color: #555;
      font-weight: 500; border-bottom: 1px solid #2a2a2a;
      text-transform: uppercase; font-size: 0.7rem; letter-spacing: 0.08em;
    }
    td { padding: 10px 12px; border-bottom: 1px solid #1a1a1a; vertical-align: middle; }
    tr:hover td { background: #141414; }
    .badge { display: inline-block; padding: 2px 8px; border-radius: 10px; font-size: 0.72rem; font-weight: 600; text-transform: uppercase; }
    .badge-person  { background: #1a2a4a; color: #5b9cf6; }
    .badge-animal  { background: #2a1a3a; color: #b57bf6; }
    .badge-fire    { background: #3a1a1a; color: #f67b5b; }
    .badge-smoke   { background: #2a2a1a; color: #d4c45b; }
    .badge-default { background: #1e1e1e; color: #aaa; }
    .action-btn {
      font-size: 0.73rem; padding: 4px 10px; border-radius: 5px;
      border: 1px solid #2a2a2a; background: #1a1a1a; color: #aaa;
      cursor: pointer; margin-right: 4px; text-decoration: none; display: inline-block;
    }
    .action-btn:hover { background: #2a2a2a; color: #fff; }
    #empty-state { color: #444; font-size: 0.85rem; padding: 24px 0; text-align: center; }

    /* ── Clip modal ──────────────────────────────────────────────────────── */
    #modal-overlay {
      display: none; position: fixed; inset: 0;
      background: rgba(0,0,0,0.85); z-index: 100;
      align-items: center; justify-content: center;
    }
    #modal-overlay.visible { display: flex; }
    #modal {
      background: #141414; border: 1px solid #2a2a2a; border-radius: 10px;
      padding: 20px; width: min(720px, 95vw); display: flex;
      flex-direction: column; gap: 14px;
    }
    #modal-header { display: flex; align-items: center; justify-content: space-between; }
    #modal-title { font-size: 0.9rem; color: #ccc; }
    #modal-close { background: none; border: none; color: #666; font-size: 1.2rem; cursor: pointer; }
    #modal-close:hover { color: #fff; }
    #modal-meta { font-size: 0.78rem; color: #555; line-height: 1.8; }
    #clip-player { width: 100%; border-radius: 6px; background: #000; max-height: 400px; }
    #modal-download {
      align-self: flex-end; font-size: 0.78rem; padding: 6px 14px;
      background: #1a3a1a; border: 1px solid #2a4a2a; color: #4caf50;
      border-radius: 6px; cursor: pointer; text-decoration: none;
    }
    #modal-download:hover { background: #2a4a2a; }
  </style>
</head>
<body>
  <header>
    <h1>&#x1F441; Work E Vision Detector</h1>
    <div id="status" class="disconnected">Disconnected</div>
  </header>

  <div id="tabs">
    <div class="tab active" data-view="live">Live Feed</div>
    <div class="tab" data-view="alerts">Alert Review</div>
  </div>

  <!-- Live view -->
  <div id="view-live" class="visible">

    <!-- Alert banner -->
    <div id="alert-banner">
      <span id="alert-icon">&#x1F6A8;</span>
      <div>
        <div id="alert-class">ALERT</div>
        <div id="alert-conf"></div>
        <div id="alert-cam"></div>
      </div>
    </div>

    <!-- Camera grid: 2 top + 1 bottom -->
    <div id="camera-grid">
      <div id="camera-row-top">
        <!-- Front camera -->
        <div class="cam-panel">
          <span class="cam-label front">Front</span>
          <div class="cam-placeholder" id="placeholder-front">Waiting for front stream...</div>
          <img class="cam-feed" id="feed-front" style="display:none" alt="Front camera" />
        </div>
        <!-- Back camera -->
        <div class="cam-panel">
          <span class="cam-label back">Back</span>
          <div class="cam-placeholder" id="placeholder-back">Waiting for back stream...</div>
          <img class="cam-feed" id="feed-back" style="display:none" alt="Back camera" />
        </div>
      </div>
      <!-- External / CCTV camera (bottom, full width) -->
      <div id="camera-row-bottom">
        <div class="cam-panel" style="height:100%">
          <span class="cam-label external">CCTV</span>
          <div class="cam-placeholder" id="placeholder-external">CCTV camera not connected</div>
          <img class="cam-feed" id="feed-external" style="display:none" alt="External camera" />
        </div>
      </div>
    </div>

    <!-- Side panel -->
    <div id="side-panel">

      <!-- Detections -->
      <div class="card">
        <h2>Detections</h2>
        <ul id="detection-list">
          <li style="color:#555">No detections yet</li>
        </ul>
      </div>

      <!-- Robot Status -->
      <div class="card">
        <h2>&#x1F916; Robot Status</h2>
        <div id="robot-status-grid">
          <div class="stat-block">
            <div class="stat-block-label">Battery</div>
            <div class="stat-block-value" id="bms-soc">--</div>
            <div class="stat-block-sub" id="bms-current">--</div>
          </div>
          <div class="stat-block">
            <div class="stat-block-label">Cycles</div>
            <div class="stat-block-value" id="bms-cycle">--</div>
            <div class="stat-block-sub">charge cycles</div>
          </div>
          <div class="stat-block">
            <div class="stat-block-label">BAT Temp</div>
            <div class="stat-block-value" id="bms-bat-temp">--</div>
            <div class="stat-block-sub">BAT1 / BAT2</div>
          </div>
          <div class="stat-block">
            <div class="stat-block-label">MOS Temp</div>
            <div class="stat-block-value" id="bms-mos-temp">--</div>
            <div class="stat-block-sub">MOSFET</div>
          </div>
          <div class="stat-block">
            <div class="stat-block-label">Board Temp</div>
            <div class="stat-block-value" id="bms-mb-temp">--</div>
            <div class="stat-block-sub">Motherboard</div>
          </div>
          <div class="stat-block">
            <div class="stat-block-label">Charge Temp</div>
            <div class="stat-block-value" id="bms-chg-temp">--</div>
            <div class="stat-block-sub">Auto-charge</div>
          </div>
          <div id="bms-status-row">
            <div id="bms-status-dot"></div>
            <span id="bms-status-text">Waiting for robot data...</span>
          </div>
          <div id="bms-offline-note" style="display:none">&#x26A0; BMS bridge offline</div>
        </div>
      </div>

    </div>
  </div>

  <!-- Alert review view -->
  <div id="view-alerts">
    <div id="alerts-header">
      <h2>Alert History</h2>
      <button id="refresh-btn" onclick="loadAlerts()">&#x21BB; Refresh</button>
    </div>
    <div id="alerts-table-wrap">
      <table>
        <thead>
          <tr><th>#</th><th>Time</th><th>Camera</th><th>Class</th><th>Confidence</th><th>Actions</th></tr>
        </thead>
        <tbody id="alerts-tbody">
          <tr><td colspan="6" id="empty-state">Loading...</td></tr>
        </tbody>
      </table>
    </div>
  </div>

  <!-- Clip modal -->
  <div id="modal-overlay">
    <div id="modal">
      <div id="modal-header">
        <span id="modal-title">Alert Clip</span>
        <button id="modal-close" onclick="closeModal()">&#x2715;</button>
      </div>
      <div id="modal-meta"></div>
      <video id="clip-player" controls autoplay></video>
      <a id="modal-download" href="#" download>&#x2B07; Download MP4</a>
    </div>
  </div>

  <script>
    // ── Tab switching ──────────────────────────────────────────────────────
    document.querySelectorAll('.tab').forEach(tab => {
      tab.addEventListener('click', () => {
        document.querySelectorAll('.tab').forEach(t => t.classList.remove('active'));
        tab.classList.add('active');
        const view = tab.dataset.view;
        document.getElementById('view-live').classList.toggle('visible', view === 'live');
        document.getElementById('view-alerts').classList.toggle('visible', view === 'alerts');
        if (view === 'alerts') loadAlerts();
      });
    });

    // ── Alert banner ───────────────────────────────────────────────────────
    const ALERT_CLASSES = new Set(['person', 'animal', 'fire', 'smoke']);
    const banner  = document.getElementById('alert-banner');
    const classEl = document.getElementById('alert-class');
    const confEl  = document.getElementById('alert-conf');
    const camEl   = document.getElementById('alert-cam');

    const bestByCam = { front: null, back: null, external: null };

    function updateBanner() {
      let best = null, bestCam = null;
      for (const [cam, det] of Object.entries(bestByCam)) {
        if (det && (!best || det.confidence > best.confidence)) {
          best = det; bestCam = cam;
        }
      }
      if (best) {
        classEl.textContent = best.class.toUpperCase() + ' DETECTED';
        confEl.textContent  = 'Confidence: ' + (best.confidence * 100).toFixed(0) + '%';
        camEl.textContent   = bestCam.toUpperCase() + ' CAMERA';
        banner.classList.add('visible');
      } else {
        banner.classList.remove('visible');
      }
    }

    function processCameraDetections(camera, detections) {
      let best = null;
      for (const d of detections) {
        if (ALERT_CLASSES.has(d.class) && (!best || d.confidence > best.confidence)) best = d;
      }
      bestByCam[camera] = best;
      updateBanner();
    }

    // ── BMS status update ──────────────────────────────────────────────────
    function updateBms(data) {
      const soc     = data.soc;
      const current = data.current_ma;
      const status  = data.status_str;
      const bat1    = data.bat1_temp;
      const bat2    = data.bat2_temp;
      const mos     = data.mos_temp;
      const cycle   = data.cycle;

      const socEl = document.getElementById('bms-soc');
      socEl.textContent = soc + '%';
      socEl.className = 'stat-block-value ' + (soc > 50 ? 'good' : soc > 20 ? 'warn' : 'danger');

      const currentEl  = document.getElementById('bms-current');
      const currentA   = (current / 1000).toFixed(2);
      currentEl.innerHTML = current >= 0
        ? '&#x2191; ' + currentA + 'A charging'
        : '&#x2193; ' + Math.abs(currentA) + 'A discharging';

      document.getElementById('bms-cycle').textContent = cycle;

      const batTempEl = document.getElementById('bms-bat-temp');
      const batMax = Math.max(bat1, bat2);
      batTempEl.textContent = bat1 + '° / ' + bat2 + '°';
      batTempEl.className = 'stat-block-value ' + (batMax > 45 ? 'danger' : batMax > 35 ? 'warn' : 'good');

      const mosTempEl = document.getElementById('bms-mos-temp');
      mosTempEl.textContent = mos + '°C';
      mosTempEl.className = 'stat-block-value ' + (mos > 60 ? 'danger' : mos > 45 ? 'warn' : 'good');

      const mbTemp  = data.mb_temp;
      const mbEl    = document.getElementById('bms-mb-temp');
      mbEl.textContent = mbTemp + '°C';
      mbEl.className = 'stat-block-value ' + (mbTemp > 70 ? 'danger' : mbTemp > 55 ? 'warn' : 'good');

      const chgTemp = data.chg_temp;
      const chgEl   = document.getElementById('bms-chg-temp');
      chgEl.textContent = chgTemp + '°C';
      chgEl.className = 'stat-block-value ' + (chgTemp > 45 ? 'danger' : chgTemp > 35 ? 'warn' : 'good');

      const dot  = document.getElementById('bms-status-dot');
      const text = document.getElementById('bms-status-text');
      text.textContent = status;
      dot.className = '';
      if (data.status === 7) dot.classList.add('charging');
      else if (data.status === 8) dot.classList.add('discharging');
      else if (data.status === 11 || data.status === 12) dot.classList.add('alarm');

      document.getElementById('bms-offline-note').style.display = 'none';
    }

    function setBmsOffline() {
      document.getElementById('bms-soc').textContent    = '--';
      document.getElementById('bms-current').textContent = '--';
      document.getElementById('bms-cycle').textContent  = '--';
      document.getElementById('bms-bat-temp').textContent = '--';
      document.getElementById('bms-mos-temp').textContent = '--';
      document.getElementById('bms-mb-temp').textContent  = '--';
      document.getElementById('bms-chg-temp').textContent = '--';
      document.getElementById('bms-status-text').textContent = 'Bridge offline';
      document.getElementById('bms-status-dot').className = '';
      document.getElementById('bms-offline-note').style.display = 'block';
    }

    // ── WebSocket ──────────────────────────────────────────────────────────
    const statusEl = document.getElementById('status');
    const detList  = document.getElementById('detection-list');

    function onFrame(camera, b64) {
      const feed        = document.getElementById('feed-' + camera);
      const placeholder = document.getElementById('placeholder-' + camera);
      if (!feed) return;
      feed.src = 'data:image/jpeg;base64,' + b64;
      if (feed.style.display === 'none') {
        feed.style.display = 'block';
        placeholder.style.display = 'none';
      }
    }

    function onDetections(camera, data) {
      const dets = data.detections || [];
      if (dets.length > 0) {
        const newItems = dets.map(d =>
          `<li>
            <span class="det-cam ${camera}">${camera}</span>
            <span style="flex:1;padding:0 6px">${d.class}</span>
            <span class="conf">${(d.confidence * 100).toFixed(0)}%</span>
          </li>`
        ).join('');
        const existing = detList.querySelectorAll('li');
        if (existing.length >= 20) {
          for (let i = existing.length - dets.length; i < existing.length; i++) {
            existing[i] && existing[i].remove();
          }
        }
        detList.insertAdjacentHTML('afterbegin', newItems);
      }
      processCameraDetections(camera, dets);
    }

    function connect() {
      const ws = new WebSocket(`ws://${location.host}/ws`);
      ws.onopen = () => {
        statusEl.textContent = 'Connected';
        statusEl.className = 'connected';
      };
      ws.onclose = () => {
        statusEl.textContent = 'Disconnected';
        statusEl.className = 'disconnected';
        setTimeout(connect, 2000);
      };
      ws.onmessage = (event) => {
        const msg = JSON.parse(event.data);
        if (msg.type === 'frame')       onFrame(msg.camera || 'front', msg.data);
        if (msg.type === 'detections')  onDetections(msg.camera || 'front', msg.data);
        if (msg.type === 'bms')         updateBms(msg.data);
        if (msg.type === 'bms_offline') setBmsOffline();
      };
    }

    connect();

    // ── Alert review ───────────────────────────────────────────────────────
    const badgeClass = cls => {
      const map = { person: 'badge-person', animal: 'badge-animal',
                    fire: 'badge-fire', smoke: 'badge-smoke' };
      return map[cls] || 'badge-default';
    };

    async function loadAlerts() {
      const tbody = document.getElementById('alerts-tbody');
      tbody.innerHTML = '<tr><td colspan="6" id="empty-state">Loading...</td></tr>';
      try {
        const res    = await fetch('/api/alerts?limit=100');
        const alerts = await res.json();
        if (!alerts.length) {
          tbody.innerHTML = '<tr><td colspan="6" id="empty-state">No alerts recorded yet.</td></tr>';
          return;
        }
        tbody.innerHTML = alerts.map(a => {
          const ts   = new Date(a.timestamp).toLocaleString();
          const conf = (a.confidence * 100).toFixed(0) + '%';
          const fn   = a.clip_path ? a.clip_path.split('/').pop() : null;
          const cam  = a.camera_name || '--';
          const playBtn = fn
            ? `<button class="action-btn" onclick="openClip('${fn}','${a.class_name}','${a.timestamp}',${a.confidence})">&#x25B6; Play</button>`
            : '<span style="color:#444">No clip</span>';
          const dlBtn = fn ? `<a class="action-btn" href="/api/clips/${fn}/download">&#x2B07;</a>` : '';
          return `<tr>
            <td style="color:#444">${a.id}</td>
            <td>${ts}</td>
            <td><span class="det-cam ${cam}">${cam}</span></td>
            <td><span class="badge ${badgeClass(a.class_name)}">${a.class_name}</span></td>
            <td style="color:#aaa">${conf}</td>
            <td>${playBtn}${dlBtn}</td>
          </tr>`;
        }).join('');
      } catch (e) {
        tbody.innerHTML = '<tr><td colspan="6" id="empty-state">Failed to load alerts.</td></tr>';
      }
    }

    function openClip(filename, className, timestamp, confidence) {
      const overlay = document.getElementById('modal-overlay');
      const player  = document.getElementById('clip-player');
      const meta    = document.getElementById('modal-meta');
      const dl      = document.getElementById('modal-download');
      const title   = document.getElementById('modal-title');
      const base    = filename.replace(/[.]avi$/, '');
      title.textContent = 'Alert \u2014 ' + className.toUpperCase();
      meta.innerHTML    = 'Time: ' + new Date(timestamp).toLocaleString() + '<br>' +
                          'Confidence: ' + (confidence * 100).toFixed(0) + '%';
      player.src = '/api/clips/' + filename;
      dl.href    = '/api/clips/' + filename + '/download';
      dl.download = base + '.mp4';
      overlay.classList.add('visible');
      player.play();
    }

    function closeModal() {
      const player = document.getElementById('clip-player');
      player.pause();
      player.src = '';
      document.getElementById('modal-overlay').classList.remove('visible');
    }

    document.getElementById('modal-overlay').addEventListener('click', e => {
      if (e.target === document.getElementById('modal-overlay')) closeModal();
    });
  </script>
</body>
</html>
"""

# ── Entry point ───────────────────────────────────────────────────────────────
def main(args=None):
    rclpy.init(args=args)
    node = WebServerNode()

    global _node_ref
    _node_ref = node

    server_config = uvicorn.Config(
        app,
        host=node._host,
        port=node._port,
        log_level='warning'
    )
    server = uvicorn.Server(server_config)
    thread = threading.Thread(target=server.run, daemon=True)
    thread.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.should_exit = True
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()