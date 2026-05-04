"""
bag_recorder_node.py
====================
Manages ros2 bag recording with automatic file rotation and retention cleanup.

Why a node instead of a raw ExecuteProcess in the launch file:
  - ExecuteProcess can't restart itself on a timer
  - A node gives us ROS2 parameters for easy runtime configuration
  - Retention cleanup needs filesystem access + logic that doesn't belong
    in a launch file

Rotation logic:
  1. On startup, start a new bag recording subprocess
  2. Every bag_duration_seconds, stop the current subprocess and start a new one
  3. After each rotation, delete bag directories older than retention_days

Each bag lands in:
  ~/b2w_patrol/bags/session_<YYYYMMDD_HHMMSS>/

Parameters (all overridable from launch file or CLI):
  bag_duration_seconds  (int,   default: 60)    — segment length; set to 3600 for production
  retention_days        (float, default: 3.0)   — how many days of bags to keep
  record                (bool,  default: true)  — set false to disable recording entirely

Topics recorded:
  /camera/image_raw/compressed   — raw JPEG frames (~15 FPS)
  /camera/annotated/compressed   — annotated JPEG frames (~5 FPS inference rate)
  /detections                    — JSON detection payloads
  /alerts                        — JSON alert payloads
"""

import os
import time
import shutil
import datetime
import subprocess

import rclpy
from rclpy.node import Node


# ── Topics to record ──────────────────────────────────────────────────────────
# Edit this list to add/remove topics without touching the rotation logic.
RECORDED_TOPICS = [
    '/front/image_raw/compressed',
    '/back/image_raw/compressed',
    '/external/image_raw/compressed',
    '/front/annotated/compressed',
    '/back/annotated/compressed',
    '/external/annotated/compressed',
    '/front/detections',
    '/back/detections',
    '/external/detections',
    '/alerts',
]

# Root directory for all bag files
BAGS_ROOT = os.path.join(os.path.expanduser('~'), 'b2w_patrol', 'bags')


class BagRecorderNode(Node):
    def __init__(self):
        super().__init__('bag_recorder_node')

        # ── Parameters ────────────────────────────────────────────────────────
        self.declare_parameter('bag_duration_seconds', 60)
        self.declare_parameter('retention_days', 3.0)
        self.declare_parameter('record', True)

        self._duration_secs  = int(
            self.get_parameter('bag_duration_seconds').value
        )
        self._retention_days = float(
            self.get_parameter('retention_days').value
        )
        self._record         = bool(self.get_parameter('record').value)

        if not self._record:
            self.get_logger().info('Recording disabled via parameter.')
            return

        os.makedirs(BAGS_ROOT, exist_ok=True)

        self._proc: subprocess.Popen | None = None

        # Start first recording immediately
        self._start_recording()

        # Rotation timer — fires every bag_duration_seconds
        self.create_timer(float(self._duration_secs), self._rotate)

        self.get_logger().info(
            f'Bag recorder started — '
            f'segment: {self._duration_secs}s, '
            f'retention: {self._retention_days} days, '
            f'output: {BAGS_ROOT}'
        )

    # ── Recording control ──────────────────────────────────────────────────────

    def _bag_path(self) -> str:
        """Generate a timestamped output path for a new bag."""
        ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        return os.path.join(BAGS_ROOT, f'session_{ts}')

    def _start_recording(self) -> None:
        """Spawn a new ros2 bag record subprocess."""
        path = self._bag_path()
        cmd  = ['ros2', 'bag', 'record'] + RECORDED_TOPICS + ['-o', path]

        self._proc = subprocess.Popen(
            cmd,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        self.get_logger().info(f'Recording started → {os.path.basename(path)}')

    def _stop_recording(self) -> None:
        """Stop the current bag recording subprocess cleanly."""
        if self._proc is None:
            return

        # SIGINT gives ros2 bag record time to write metadata.yaml cleanly.
        # Without this, ros2 bag info on the resulting bag will fail.
        self._proc.send_signal(subprocess.signal.SIGINT)
        try:
            self._proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            self.get_logger().warn(
                'Bag recorder did not stop within 10s — force killing.'
            )
            self._proc.kill()
            self._proc.wait()

        self._proc = None
        self.get_logger().info('Recording stopped.')

    def _rotate(self) -> None:
        """Stop current bag, clean up old bags, start a new bag."""
        self.get_logger().info('Rotating bag...')
        self._stop_recording()
        self._cleanup_old_bags()
        self._start_recording()

    # ── Retention cleanup ──────────────────────────────────────────────────────

    def _cleanup_old_bags(self) -> None:
        """
        Delete bag directories older than retention_days.

        Only removes directories matching the session_YYYYMMDD_HHMMSS pattern
        to avoid accidentally deleting unrelated files in the bags directory.
        """
        cutoff = time.time() - self._retention_days * 86400

        try:
            entries = os.listdir(BAGS_ROOT)
        except OSError:
            return

        for entry in entries:
            if not entry.startswith('session_'):
                continue

            full_path = os.path.join(BAGS_ROOT, entry)

            if not os.path.isdir(full_path):
                continue

            try:
                mtime = os.path.getmtime(full_path)
            except OSError:
                continue

            if mtime < cutoff:
                try:
                    shutil.rmtree(full_path)
                    self.get_logger().info(f'Deleted old bag: {entry}')
                except OSError as e:
                    self.get_logger().warn(f'Failed to delete {entry}: {e}')

    # ── Shutdown ───────────────────────────────────────────────────────────────

    def destroy_node(self):
        """Stop the recording subprocess before the node shuts down."""
        if self._record:
            self.get_logger().info('Shutting down — stopping bag recorder.')
            self._stop_recording()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BagRecorderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
