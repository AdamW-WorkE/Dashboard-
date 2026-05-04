#!/bin/bash
# =============================================================================
# start.sh — Work E Vision Detector full system launcher
# =============================================================================
# Starts the entire stack with a single command from WSL:
#
#   Robot side (via SSH):
#     1. MediaMTX RTSP server
#     2. B2W camera publisher (front + back SDK2 → RTSP)
#     3. BMS bridge (SDK2 LowState → HTTP REST)
#
#   Laptop side (WSL):
#     4. ROS2 launch (camera nodes, inference, web server, bag recorder)
#
# Usage:
#   ./start.sh             — full stack
#   ./start.sh --no-robot  — skip robot SSH steps (robot already running)
#   ./start.sh --no-record — disable bag recording
#
# Stop: Ctrl+C — robot-side processes are killed automatically on exit.
# =============================================================================

set -e

# ── Config ────────────────────────────────────────────────────────────────────
ROBOT_USER="unitree"
ROBOT_IP="192.168.123.165"
ROBOT_DASHBOARD="/home/unitree/adam/dashboard"
ROBOT_BMS_BRIDGE="/home/unitree/bms_bridge.py"

ROS2_WS="$HOME/b2w_patrol"
VENV="$ROS2_WS/.venv"

# ── Argument parsing ──────────────────────────────────────────────────────────
START_ROBOT=true
RECORD=true

for arg in "$@"; do
  case $arg in
    --no-robot)  START_ROBOT=false ;;
    --no-record) RECORD=false ;;
    --help|-h)
      echo "Usage: ./start.sh [--no-robot] [--no-record]"
      exit 0
      ;;
  esac
done

# ── Colours ───────────────────────────────────────────────────────────────────
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
CYAN='\033[0;36m'
NC='\033[0m'

log()  { echo -e "${GREEN}[START]${NC} $1"; }
warn() { echo -e "${YELLOW}[WARN]${NC}  $1"; }
err()  { echo -e "${RED}[ERROR]${NC} $1"; }
info() { echo -e "${CYAN}[INFO]${NC}  $1"; }

# ── Cleanup on exit ───────────────────────────────────────────────────────────
ROBOT_PIDS_FILE="/tmp/b2w_robot_pids"

cleanup() {
  echo ""
  log "Shutting down..."

  # Kill robot-side processes
  if [ "$START_ROBOT" = true ] && [ -f "$ROBOT_PIDS_FILE" ]; do
    info "Stopping robot-side processes..."
    ssh "${ROBOT_USER}@${ROBOT_IP}" "
      kill \$(cat /tmp/mediamtx.pid)         2>/dev/null || true
      kill \$(cat /tmp/b2w_publisher.pid)    2>/dev/null || true
      kill \$(cat /tmp/bms_bridge.pid)       2>/dev/null || true
    " 2>/dev/null || warn "Could not stop some robot processes (may have already exited)"
    rm -f "$ROBOT_PIDS_FILE"
  fi

  log "Done."
}

trap cleanup EXIT INT TERM

# ── Banner ────────────────────────────────────────────────────────────────────
echo ""
echo -e "${CYAN}╔══════════════════════════════════════════╗${NC}"
echo -e "${CYAN}║     Work E Vision Detector               ║${NC}"
echo -e "${CYAN}║     Full System Launcher                 ║${NC}"
echo -e "${CYAN}╚══════════════════════════════════════════╝${NC}"
echo ""

# ── Step 1: Robot-side startup ────────────────────────────────────────────────
if [ "$START_ROBOT" = true ]; then
  log "Connecting to robot at ${ROBOT_IP}..."

  # Test connectivity
  if ! ssh -o ConnectTimeout=5 "${ROBOT_USER}@${ROBOT_IP}" "echo ok" &>/dev/null; then
    err "Cannot reach robot at ${ROBOT_IP}. Is it powered on and connected?"
    exit 1
  fi
  log "Robot reachable."

  # Kill any leftover processes from previous runs
  info "Cleaning up stale robot processes..."
  ssh "${ROBOT_USER}@${ROBOT_IP}" "
    pkill -f mediamtx            2>/dev/null || true
    pkill -f b2w_mediamtx_publisher 2>/dev/null || true
    pkill -f bms_bridge          2>/dev/null || true
    sleep 1
  " 2>/dev/null || true

  # Start MediaMTX
  log "Starting MediaMTX on robot..."
  ssh "${ROBOT_USER}@${ROBOT_IP}" "
    cd ${ROBOT_DASHBOARD}
    nohup ./mediamtx configs/mediamtx.yml > /tmp/mediamtx.log 2>&1 &
    echo \$! > /tmp/mediamtx.pid
  "
  sleep 2

  # Start camera publisher
  log "Starting B2W camera publisher on robot..."
  ssh "${ROBOT_USER}@${ROBOT_IP}" "
    cd ${ROBOT_DASHBOARD}
    nohup python3 b2w_mediamtx_publisher.py > /tmp/b2w_publisher.log 2>&1 &
    echo \$! > /tmp/b2w_publisher.pid
  "
  sleep 3

  # Start BMS bridge
  log "Starting BMS bridge on robot..."
  ssh "${ROBOT_USER}@${ROBOT_IP}" "
    nohup python3 ${ROBOT_BMS_BRIDGE} > /tmp/bms_bridge.log 2>&1 &
    echo \$! > /tmp/bms_bridge.pid
  "
  sleep 2

  # Verify RTSP streams are up
  log "Verifying RTSP streams..."
  for stream in front back; do
    if ffprobe -v error -rtsp_transport tcp \
        -i "rtsp://${ROBOT_IP}:8554/${stream}" \
        -show_entries stream=codec_type -of csv=p=0 2>/dev/null | grep -q video; then
      log "  ✓ ${stream} stream OK"
    else
      warn "  ✗ ${stream} stream not ready yet (inference node will retry)"
    fi
  done

  # Verify BMS bridge
  if curl -sf "http://${ROBOT_IP}:9090/bms" | grep -q "soc"; then
    SOC=$(curl -sf "http://${ROBOT_IP}:9090/bms" | python3 -c "import sys,json; d=json.load(sys.stdin); print(d['soc'])")
    log "  ✓ BMS bridge OK — Battery: ${SOC}%"
  else
    warn "  ✗ BMS bridge not responding (dashboard will show offline)"
  fi

  touch "$ROBOT_PIDS_FILE"
else
  warn "Skipping robot startup (--no-robot)"
fi

# ── Step 2: WSL environment setup ─────────────────────────────────────────────
log "Setting up WSL environment..."

if [ ! -f "$VENV/bin/activate" ]; then
  err "Virtual environment not found at $VENV"
  exit 1
fi

source "$VENV/bin/activate"
source "$ROS2_WS/ros2_ws/install/setup.bash"

# ── Step 3: Launch ROS2 stack ─────────────────────────────────────────────────
echo ""
log "Launching ROS2 stack..."
info "Dashboard will be available at http://localhost:8000"
info "Press Ctrl+C to stop everything."
echo ""

LAUNCH_ARGS="record:=${RECORD}"

cd "$ROS2_WS"
ros2 launch b2w_bringup dev.launch.py $LAUNCH_ARGS
