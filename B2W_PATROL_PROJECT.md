# B2W Patrol Dashboard — Full Project Documentation

**Project:** Real-time robot monitoring and patrol system for Unitree B2W quadruped robot  
**Stack:** ROS2 Humble, Python, YOLO, OpenVINO, FastAPI, WebSocket, SQLite  
**Environment:** WSL2 (Ubuntu 22.04) on Windows 11 laptop → deploys to robot onboard PC  

---

## Project History & Evolution

### Phase 1 — First Prototype (April 2026, Week 1)
**Goal:** Get camera feeds from the robot displaying on a laptop with YOLO detection.

The very first version was a simple OpenCV `cv2.imshow()` window with YOLO inference running on a webcam. This established the basic inference loop.

The first major challenge was accessing the robot's cameras. The B2W exposes camera data in two ways:
- **ROS2 topics** (`/front_videohub/videostream`, `/back_videohub/videostream`) — uses the `unitree_go/msg/Go2FrontVideoData` message type with three `uint8[]` fields (`video720p`, `video360p`, `video180p`). These are proprietary binary payloads with no public decoder — not H.264, not JPEG, not any standard format. ROS2 was ruled out as a camera source.
- **Unitree SDK2** (`FrontVideoClient`, `BackVideoClient`) — outputs raw H.264 NAL units directly, which can be piped into ffmpeg.

**Working pipeline established:**
```
Robot: SDK2 FrontVideoClient/BackVideoClient → ffmpeg H.264 encode → MediaMTX RTSP server
Laptop: ffmpeg subprocess pipe → OpenCV frames → YOLO inference → cv2.imshow()
```

RTSP streams served at:
- `rtsp://192.168.123.165:8554/front`
- `rtsp://192.168.123.165:8554/back`

Robot IP: `192.168.123.165` | Laptop IP: `192.168.123.222`

---

### Phase 2 — PyQt6 Dashboard (April 2026, Week 1-2)
**Goal:** Replace the `cv2.imshow()` window with a proper professional UI.

Built `b2w_yolo_dashboard.py` — a full PyQt6 desktop application with:
- Dual camera viewports (front + back RTSP streams)
- Scrollable event log sidebar with detection history
- Metric cards: FPS, detection count, alert count, active backend
- Camera status indicators
- Alert banner with class name display (e.g. `🚨 ALERT — DOG DETECTED`)
- Dark theme throughout
- CLI backend selector: `--backend cpu|cuda|openvino|auto`

Key architecture: `YoloWorkerThread` (QThread) per camera, Qt signals/slots for frame delivery, ByteTrack tracking with `persist=True` for stable track IDs, detection cooldown/deduplication via `MIN_FRAMES_TO_LOG=4`.

**Issues fixed during this phase:**
- RTSP 404 errors on startup — fixed with a stream probe against MediaMTX REST API before connecting
- Permanent thread hangs from `cv2.VideoCapture` blocking on Windows — fixed by switching to ffmpeg subprocess pipes with hard timeouts
- Detection log flooding — fixed with ByteTrack track IDs + stability threshold + 10s cooldown
- `--backend cuda` crash on battery (dGPU disabled) — added `torch.cuda.is_available()` guard with fallback
- `--backend openvino` zero detections — `device_kw` not threaded through all `_start_streams` instantiation sites; fixed
- Qt color parsing: Qt reads 8-digit hex as `#AARRGGBB` not `#RRGGBBAA` — switched to `rgba()` syntax
- Alert banner flashing off immediately — fixed to persist for full `ALERT_DURATION`
- `setVisible(False)` reserving Qt grid cells — fixed with full grid rebuilds in `_on_view_changed`

---

### Phase 3 — Third Camera + Multiprocessing (April 2026, Week 2)
**Goal:** Add external IP camera; fix system-level freezes from concurrent YOLO inference.

Added third RTSP stream: `rtsp://admin:Work3robotics@C93A@192.168.123.135:554/stream2`

Camera layout restructured from vertical stack to `QGridLayout`:
- Front + Back side-by-side (top row)
- External camera full-width (bottom row)

**Critical architectural change:** Replaced `YoloWorkerThread` (QThread) with `YoloProcessManager` + `ResultBridgeThread` using `multiprocessing.Process`, `SharedMemory`, and `mp.Queue`. Root cause of freezes: shared CUDA contexts across threads — even with separate YOLO instances per thread — cause system-level freezes during concurrent inference. Each process now gets an isolated CUDA context.

Event log camera pills fixed — added violet for external camera (cyan=front, amber=back, violet=ext).

---

### Phase 4 — Architecture Rethink: ROS2-Native System (April 2026, Week 2)
**Goal:** Move from desktop-first monolith to a product-grade distributed system.

Clean break from PyQt6. New architecture designed:
```
[Product Architecture]
Camera source → /camera/image_raw (ROS2 topic)
             → inference node → /detections + /camera/annotated
             → bag recorder (continuous logging)
             → alert publisher → /alerts
             → WebSocket server → browser dashboard
```

New project location: `~/b2w_patrol/ros2_ws/`

Four ROS2 packages created:
- `b2w_camera` — webcam node (USB webcam as stand-in for robot cameras during dev)
- `b2w_inference` — YOLO inference node with OpenVINO backend
- `b2w_web_server` — FastAPI + WebSocket bridge to browser
- `b2w_bringup` — launch files and configuration

Development uses USB webcam via WSL2 (`usbipd attach --wsl --busid 2-4` required from Windows PowerShell admin).

---

### Phase 5 — ROS2 Pipeline Working (April 2026, Week 2-3)
**Goal:** Get all nodes running, bag recording, compressed topics.

Pipeline working end-to-end:
```
webcam_node → /camera/image_raw → inference_node → /detections + /camera/annotated
                                                 → /camera/annotated/compressed
web_server_node subscribes to /camera/annotated → WebSocket → browser
ros2 bag records: /camera/image_raw/compressed + /camera/annotated/compressed + /detections
```

Storage benchmark: ~1.9 GB/hour for compressed JPEG recording.

Key fixes:
- OpenVINO static shapes — model input shape fixed at export time; re-export required when changing `imgsz`
- ROS2 daemon staleness — `ros2 daemon stop && ros2 daemon start` when topics missing
- WSL2 domain ID trap — `.bashrc` stacking multiple project overrides causes RMW conflicts
- usbipd caps camera at ~5 FPS — USB-over-IP bandwidth limitation, not a node issue

**ROS2 camera integration investigated and ruled out for robot deployment** — `unitree_go/msg/Go2FrontVideoData` wire format is proprietary; RTSP/SDK2 pipeline retained for robot camera access.

---

### Phase 6 — Alert System + Clip Recording (April 2026, Session of April 23)
**Goal:** Implement alert publishing, dashcam-style clip recording, and alert review UI.

Three layers implemented end-to-end:

**`inference_node.py` changes:**
- New parameter: `alert_classes` (default: `person,animal,fire,smoke`)
- Rolling pre-alert buffer using `collections.deque(maxlen = pre_alert_seconds * inference_fps)`
- On alert trigger: snapshot pre-buffer + collect `post_alert_seconds` of frames
- Write MJPEG AVI clip in daemon thread (never blocks inference)
- Publish `/alerts` topic as JSON: `{timestamp, class_name, confidence}`
- Parameters: `pre_alert_seconds` (10s), `post_alert_seconds` (10s)
- Clips saved to: `~/b2w_patrol/clips/clip_<timestamp>_<class>.avi`

**`alert_db.py` created** (`b2w_inference` package):
- SQLite database at `~/b2w_patrol/clips/alerts.db`
- Schema: `id, timestamp, class_name, confidence, clip_path, mp4_path`
- Thread-safe: per-call connection open/close

**`web_server_node.py` changes:**
- REST endpoints added:
  - `GET /api/alerts?limit=N` — returns JSON array newest first
  - `GET /api/clips/{filename}` — inline MP4 playback (converts AVI→H.264 on first request)
  - `GET /api/clips/{filename}/download` — forced browser download
- ffmpeg H.264 re-encode: `ffmpeg -y -i input.avi -c:v libx264 -preset fast -crf 23 -an output.mp4`
- Per-file threading lock prevents duplicate concurrent conversions

**Dashboard changes:**
- Tab bar: **Live Feed** | **Alert Review**
- Alert Review table: #, Time, Class badge, Confidence, Play/Download
- Modal video player with metadata overlay
- Class badges color-coded: person=blue, animal=purple, fire=red/orange, smoke=yellow

**Key gotcha discovered:** MJPEG in MP4 container is not browser-playable. `ffmpeg -c:v copy` puts MJPEG codec into MP4 wrapper — browsers reject this. Must re-encode to H.264.

---

### Phase 7 — Stability Fixes + b2w_common (April 2026, Session of April 24)
**Goal:** Fix clip overproduction, SQLite concurrent access, consolidate shared code.

**Fix 1 — Track ID-based alert suppression:**
- Switched `inference_node.py` from `model.predict()` to `model.track(persist=True)`
- ByteTrack now assigns stable `track_id`s per entity
- `_alerted_track_ids: set[int]` tracks which IDs have already fired alerts
- Same person walking around for 10 minutes → one alert, not one every 20 seconds
- `_cooldown_until: float` — 30s post-clip cooldown as safety net for ID reassignment after occlusion
- `_find_alert_detection()` now requires: cooldown expired + class in alert set + track_id is novel
- Track IDs now included in `/detections` payload for downstream use

**Fix 2 — SQLite concurrent access:**
- Centralized `_db_connect()` helper in `web_server_node.py` with `timeout=5` and `check_same_thread=False`
- `check_same_thread=False` required because FastAPI dispatches handlers via thread pool
- `timeout=5` prevents silent `SQLITE_BUSY` failures when inference holds write lock

**Fix 3 — `b2w_common` shared package:**
- New ROS2 package `b2w_common` — pure Python, no rclpy dependency
- `alert_db.py` moved here as single source of truth
- Added `get_alert_by_clip()` function (was missing from original)
- `b2w_inference/package.xml` and `b2w_web_server/package.xml` both declare `<depend>b2w_common</depend>`
- `web_server_node.py` removes all inlined DB helpers, imports from `b2w_common.alert_db`
- colcon resolves build order automatically via package.xml dependency declarations

---

### Phase 8 — Bag Rotation + Live Alert Banner (April 2026, Session of April 24)
**Goal:** Implement 1-hour bag rotation with 3-day retention; add live alert banner to dashboard.

**Bag rotation — `bag_recorder_node.py` (new, in `b2w_bringup`):**
- Replaces raw `ExecuteProcess` in launch file
- Spawns `ros2 bag record` as a subprocess
- Rotation timer: kills current subprocess, starts new one every `bag_duration_seconds`
- SIGINT sent for clean shutdown (ensures `metadata.yaml` written correctly)
- Retention cleanup: deletes `session_*` directories older than `retention_days` days
- Only removes directories matching `session_` prefix — safe against accidental deletion
- Default: 60s segments for dev, change `bag_duration:=3600` for production
- Topics recorded: `/camera/image_raw/compressed`, `/camera/annotated/compressed`, `/detections`, `/alerts`

**`dev.launch.py` changes:**
- Replaces `ExecuteProcess` bag record with `bag_recorder_node`
- New launch arguments: `bag_duration` (default: 60), `retention_days` (default: 3.0)
- Developers override at launch: `ros2 launch b2w_bringup dev.launch.py bag_duration:=3600`

**`b2w_bringup/setup.py` changes:**
- Registers `bag_recorder_node` as console script entry point

**Live alert banner:**
- Banner driven by `/detections` topic (continuous 5 FPS), not one-shot `/alerts`
- Scans every detection message for alert-class entities
- Shows highest-confidence alert-class detection's name and confidence
- Hides automatically when no alert-class entities present
- Updates dynamically — if person leaves and fire appears, banner switches to FIRE DETECTED
- Design: full-width across video panel, pulsing red border, glowing siren icon, large text
- CSS animations: `pulse-border` (glow pulses), `pulse-icon` (siren scales)
- `ALERT_CLASSES` set in JS must match `alert_classes` parameter in `inference_node`

---

## Current System Architecture

```
[Webcam / Robot Camera]
         │
         ▼
┌─────────────────┐
│  webcam_node    │  b2w_camera — publishes at 15 FPS
└────────┬────────┘
         │ /camera/image_raw
         │ /camera/image_raw/compressed
         ▼
┌─────────────────┐
│ inference_node  │  b2w_inference — YOLO+ByteTrack at 5 FPS
│                 │  alert suppression via track_id
│                 │  rolling buffer clip recording
└──┬──────┬───────┘
   │      │ /detections /alerts
   │      │ /camera/annotated
   │      │ /camera/annotated/compressed
   │      ▼
   │  ┌─────────────────┐
   │  │ web_server_node │  b2w_web_server
   │  │                 │  FastAPI + WebSocket → browser
   │  │                 │  REST: /api/alerts, /api/clips/*
   │  └─────────────────┘
   │
   ▼
┌─────────────────┐
│bag_recorder_node│  b2w_bringup — rotation + retention
└────────┬────────┘
         │ spawns
         ▼
┌─────────────────┐
│rosbag2_recorder │  ROS2 built-in
└─────────────────┘

Shared:
┌─────────────────┐
│   b2w_common    │  alert_db.py — SQLite helpers
│                 │  imported by inference + web_server
└─────────────────┘
```

---

## ROS2 Topic Reference

| Topic | Publisher | Subscribers | Content |
|-------|-----------|-------------|---------|
| `/camera/image_raw` | `webcam_node` | `inference_node` | Raw BGR frames, uncompressed |
| `/camera/image_raw/compressed` | `webcam_node` | `rosbag2_recorder` | JPEG-compressed raw frames |
| `/camera/annotated` | `inference_node` | `web_server_node` | YOLO-annotated frames, uncompressed |
| `/camera/annotated/compressed` | `inference_node` | `rosbag2_recorder` | JPEG-compressed annotated frames |
| `/detections` | `inference_node` | `web_server_node`, `rosbag2_recorder` | JSON: `{timestamp, detections: [{class, confidence, bbox, track_id}]}` |
| `/alerts` | `inference_node` | `rosbag2_recorder` | JSON: `{timestamp, class_name, confidence, track_id}` |
| `/web_commands` | `web_server_node` | *(not yet consumed)* | JSON teleop commands from browser |
| `/events/write_split` | `rosbag2_recorder` | *(internal)* | Bag file rotation signal |
| `/parameter_events` | all nodes | *(ROS2 internal)* | Parameter change notifications |
| `/rosout` | all nodes | *(ROS2 internal)* | Aggregated log stream |

---

## Package Structure

```
~/b2w_patrol/
├── ros2_ws/
│   └── src/
│       ├── b2w_camera/          — webcam_node
│       ├── b2w_inference/       — inference_node
│       ├── b2w_web_server/      — web_server_node
│       ├── b2w_bringup/         — launch files, bag_recorder_node
│       └── b2w_common/          — alert_db.py (shared, no ROS deps)
├── bags/
│   └── session_<YYYYMMDD_HHMMSS>/   — 1-hour bag segments
├── clips/
│   ├── clip_<timestamp>_<class>.avi  — raw alert clips
│   ├── clip_<timestamp>_<class>.mp4  — H.264 converted (on first play)
│   └── alerts.db                     — SQLite alert metadata
└── config/
    └── yolo26n_openvino_model/       — OpenVINO exported model
```

---

## Alert System Design

### Trigger Logic (inference_node.py)
Three gates must all pass for an alert to fire:
1. **Cooldown expired** — 30s after last clip completes
2. **Class in alert set** — `{person, animal, fire, smoke}` (configurable via ROS2 param)
3. **Novel track_id** — ByteTrack ID not already in `_alerted_track_ids`

Once triggered:
- Track ID added to `_alerted_track_ids` (suppresses re-trigger while same entity visible)
- Pre-alert buffer (10s) + post-alert frames (10s) collected
- MJPEG AVI written in daemon thread
- Record inserted into `alerts.db`

When entity leaves frame:
- ByteTrack drops the track ID
- `_alerted_track_ids &= active_track_ids` prunes it
- Entity re-entering frame with new ID can trigger fresh alert

### Database Schema
```sql
alerts (
    id          INTEGER PRIMARY KEY AUTOINCREMENT,
    timestamp   TEXT NOT NULL,   -- ISO 8601 trigger time
    class_name  TEXT NOT NULL,
    confidence  REAL NOT NULL,
    clip_path   TEXT NOT NULL,   -- absolute path to .avi
    mp4_path    TEXT             -- absolute path to .mp4, NULL until converted
)
```

### Live Banner (browser)
- Driven by `/detections` topic — updates at inference FPS (5 Hz)
- Shows highest-confidence alert-class detection currently in frame
- Disappears when no alert-class entity detected
- Updates dynamically if class changes (e.g. person leaves, fire detected)

---

## How to Run

```bash
cd ~/b2w_patrol
source ros2_ws/install/setup.bash
source .venv/bin/activate
ros2 launch b2w_bringup dev.launch.py
```

Dashboard: `http://localhost:8000`

### Launch Overrides
```bash
# Dev (default — 1 minute bags)
ros2 launch b2w_bringup dev.launch.py

# Production bag duration
ros2 launch b2w_bringup dev.launch.py bag_duration:=3600 retention_days:=3.0

# Different camera
ros2 launch b2w_bringup dev.launch.py camera_index:=1

# Disable recording
ros2 launch b2w_bringup dev.launch.py record:=false

# GPU inference
ros2 launch b2w_bringup dev.launch.py device:=GPU
```

### WSL2 Webcam Setup (required before launch)
```bash
# Windows PowerShell (Admin)
usbipd list
usbipd attach --wsl --busid <busid>
```

---

## Accumulated Gotchas

| Issue | Root Cause | Fix |
|-------|-----------|-----|
| Qt 8-digit hex wrong colors | Qt parses `#RRGGBBAA` as `#AARRGGBB` | Use `rgba()` syntax |
| `setVisible(False)` reserves grid space | Qt keeps space for hidden widgets | Full grid rebuild on layout change |
| Shared CUDA contexts freeze system | Even separate YOLO instances share context across threads | Use `multiprocessing.Process`, one per camera |
| `stderr=DEVNULL` hides ffmpeg errors | Suppressing stderr makes rejected flags appear as silent connection drops | Restore stderr capture before diagnosing stall issues |
| `--symlink-install` doesn't symlink `.py` | colcon copies Python files even with symlink flag | Manually copy src → install or rebuild after edits |
| MJPEG in MP4 = unplayable in browser | `ffmpeg -c:v copy` puts MJPEG codec in MP4 wrapper; browsers reject it | Re-encode to H.264 with `libx264` |
| SQLite `ProgrammingError` in FastAPI | FastAPI thread pool uses different thread than connection opener | Add `check_same_thread=False` to `sqlite3.connect()` |
| OpenVINO static shapes | Model input shape fixed at export time | Re-export when changing `imgsz` |
| ROS2 daemon staleness | Daemon caches old graph state | `ros2 daemon stop && ros2 daemon start` |
| WSL2 domain ID conflicts | `.bashrc` stacks multiple project `ROS_DOMAIN_ID` exports | Use clean per-project sourcing |
| DDS middleware mismatch | Robot uses CycloneDDS; mismatched middleware silently prevents callbacks | Ensure `rmw_cyclonedds_cpp` on connecting machines |
| `ros2 bag info` fails mid-recording | `metadata.yaml` only written on clean shutdown | Use SIGINT not SIGKILL to stop recorder |
| `b2w_common` not found after build | colcon install path different from `ros2_ws/install` | Always use `--build-base ros2_ws/build --install-base ros2_ws/install` |
| Unitree camera topics not decodable | `Go2FrontVideoData` uses proprietary wire format, not H.264/JPEG | Use SDK2 → MediaMTX → RTSP pipeline instead |

---

## Deferred Work

### High Priority (blocks robot deployment)
1. **Robot camera bridge node** — `b2w_camera` node for H.264 NAL decoding via persistent ffmpeg pipe from SDK2. Required before deploying to real robot.
2. **Graceful shutdown** — uvicorn thread ignores SIGINT/SIGTERM. Risk of SQLite corruption if recording during shutdown.

### Medium Priority
3. **OpenVINO GPU backend validation** — Development uses CPU. Robot's Iris Xe iGPU should be validated with `device:=GPU`.
4. **Teleop node** — `/web_commands` topic published but not consumed. Needs a subscriber that translates to Unitree sport API.
5. **Multi-camera support** — Currently single webcam. Architecture supports multiple but not yet wired.
6. **H.264 bag recording** — Current bags use JPEG compression (~2 GB/hour). H.264 would reduce to ~0.2–0.4 GB/hour with `image_transport`.

### Lower Priority
7. **Docker deployment** — Containerize for reproducible robot deployment.
8. **`.bashrc` cleanup** — Multiple stacked project overrides (Go2, G1, b2w_patrol) risk domain ID / RMW confusion.
9. **Web dashboard on robot** — Currently laptop-hosted; target is robot-hosted accessible over WiFi.
10. **ffmpeg stream stall fix** — `-stimeout` flag diagnostic deferred from PyQt6 era. Needs stderr capture restored before reapplication.
