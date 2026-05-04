"""
rtsp_camera_node.py
===================
Reads frames from an RTSP stream via ffmpeg subprocess pipe and publishes
them to /{camera_name}/image_raw (sensor_msgs/Image) at a configurable FPS.

Also publishes /{camera_name}/image_raw/compressed (sensor_msgs/CompressedImage)
as JPEG for efficient bag recording.

This node is the robot camera bridge — it replaces webcam_node.py when
deploying to the real robot. It uses ffmpeg subprocess pipes instead of
cv2.VideoCapture to avoid RTSP blocking hangs.

Parameters:
    rtsp_url     (str)   — RTSP stream URL (required, no default)
    camera_name  (str)   — Used to namespace topics: /{camera_name}/image_raw
                           e.g. 'front' → /front/image_raw
    publish_fps  (float) — Timer rate for publishing frames (default: 15.0)
    jpeg_quality (int)   — JPEG compression quality for compressed topic (default: 70)

Topics published:
    /{camera_name}/image_raw            — sensor_msgs/Image (raw BGR)
    /{camera_name}/image_raw/compressed — sensor_msgs/CompressedImage (JPEG)

Usage (manual):
    ros2 run b2w_camera rtsp_camera_node \\
        --ros-args \\
        -p rtsp_url:=rtsp://192.168.123.165:8554/front \\
        -p camera_name:=front

Notes:
    - Frame resolution is fixed at 640x480 (B2W MediaMTX output).
      If the stream resolution changes, update FRAME_WIDTH/FRAME_HEIGHT.
    - A watchdog thread monitors frame delivery. If no frame arrives within
      WATCHDOG_TIMEOUT_S seconds, it kills ffmpeg to unblock the pipe read,
      triggering an automatic restart.
    - A stderr drain thread reads ffmpeg's stderr pipe continuously and logs
      each line via the ROS logger. Without this, the stderr pipe buffer
      fills up (~64KB) and ffmpeg blocks, freezing stdout and causing the
      watchdog to trigger unnecessarily.
    - If ffmpeg process dies unexpectedly, the node logs an error and
      attempts to restart the subprocess after a short delay.
    - _latest_frame is cleared to None on ffmpeg death so the publish timer
      does not repeat stale frames during the restart window.
"""

import subprocess
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CompressedImage


# Delay before attempting ffmpeg restart after unexpected exit
RESTART_DELAY_S = 1.0

# If no frame arrives within this many seconds, the watchdog kills ffmpeg.
WATCHDOG_TIMEOUT_S = 3.0


class RtspCameraNode(Node):
    def __init__(self):
        super().__init__('rtsp_camera_node')

        # ── Parameters ────────────────────────────────────────────────────────
        self.declare_parameter('rtsp_url',     '')
        self.declare_parameter('camera_name',  'camera')
        self.declare_parameter('publish_fps',  15.0)
        self.declare_parameter('jpeg_quality', 70)
        self.declare_parameter('frame_width',  640)
        self.declare_parameter('frame_height', 480)

        self._rtsp_url      = self.get_parameter('rtsp_url').value
        self._camera_name   = self.get_parameter('camera_name').value
        self._jpeg_quality  = self.get_parameter('jpeg_quality').value
        publish_fps         = self.get_parameter('publish_fps').value
        self._frame_width   = self.get_parameter('frame_width').value
        self._frame_height  = self.get_parameter('frame_height').value
        self._frame_bytes   = self._frame_width * self._frame_height * 3

        if not self._rtsp_url:
            self.get_logger().error('Parameter rtsp_url is required but not set.')
            raise RuntimeError('rtsp_url parameter missing')

        # ── Shared frame buffer ───────────────────────────────────────────────
        self._latest_frame = None
        self._frame_lock   = threading.Lock()

        # ── ffmpeg subprocess state ───────────────────────────────────────────
        self._proc            = None
        self._stop_event      = threading.Event()
        self._last_frame_time = time.monotonic()  # updated on every good frame

        # ── Background capture thread ─────────────────────────────────────────
        self._capture_thread = threading.Thread(
            target=self._capture_loop, daemon=True)
        self._capture_thread.start()

        # ── Watchdog thread ───────────────────────────────────────────────────
        # Monitors time since last frame. If it exceeds WATCHDOG_TIMEOUT_S,
        # kills the ffmpeg process to unblock the blocking read() in the
        # capture loop, triggering an automatic restart.
        self._watchdog_thread = threading.Thread(
            target=self._watchdog_loop, daemon=True)
        self._watchdog_thread.start()

        # ── Publishers ────────────────────────────────────────────────────────
        raw_topic  = f'/{self._camera_name}/image_raw'
        comp_topic = f'/{self._camera_name}/image_raw/compressed'

        self._pub_raw        = self.create_publisher(Image,           raw_topic,  10)
        self._pub_compressed = self.create_publisher(CompressedImage, comp_topic, 10)

        # ── Timer drives publish loop ─────────────────────────────────────────
        period = 1.0 / publish_fps
        self._timer = self.create_timer(period, self._timer_callback)

        self.get_logger().info(
            f'RTSP camera node ready — stream: {self._rtsp_url} | '
            f'topics: {raw_topic}, {comp_topic} | '
            f'FPS: {publish_fps} | JPEG quality: {self._jpeg_quality}'
        )

    # ── ffmpeg process builder ────────────────────────────────────────────────
    def _start_ffmpeg(self) -> subprocess.Popen:
        """
        Spawn an ffmpeg subprocess that decodes the RTSP stream and pipes
        raw BGR24 frames to stdout.

        -rtsp_transport tcp:
            Forces TCP transport. UDP causes packet loss on WiFi which
            manifests as green/corrupted frames.

        -an: No audio — we only want video frames.

        -f rawvideo -pix_fmt bgr24:
            Output raw BGR24 — matches OpenCV's native format directly.
            Avoids any re-encoding overhead on the receiving end.

        stderr=subprocess.PIPE + drain thread:
            stderr must be drained continuously. If left unread, the OS pipe
            buffer (~64KB) fills up and ffmpeg blocks on its next stderr
            write, freezing stdout delivery entirely. The _stderr_drain_loop
            reads and logs each line so the buffer never fills.

        Note: -reconnect flags are not supported for RTSP in this ffmpeg
        version and are silently rejected (manifests as 0-byte reads on
        startup). Reconnection is handled by the watchdog + restart loop.
        """
        cmd = [
            'ffmpeg',
            '-loglevel',       'error',
            '-probesize',      '32768',
            '-analyzeduration','0',
            '-fflags',         'nobuffer+discardcorrupt',
            '-err_detect',     'ignore_err',
            '-flags',          'low_delay',
            '-rtsp_transport', 'tcp',
            '-i',              self._rtsp_url,
            '-an',
            '-f',              'rawvideo',
            '-pix_fmt',        'bgr24',
            '-s',              f'{self._frame_width}x{self._frame_height}',
            'pipe:1',
        ]
        return subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )

    # ── Stderr drain loop (background thread, one per ffmpeg process) ─────────
    def _stderr_drain_loop(self, proc: subprocess.Popen):
        """
        Reads ffmpeg's stderr line by line and logs each line via the ROS
        logger. Exits when the pipe closes (ffmpeg has exited).

        This must run as a daemon thread for every ffmpeg subprocess.
        Without it, the stderr pipe buffer fills and ffmpeg blocks,
        freezing frame delivery on stdout.
        """
        try:
            for raw_line in proc.stderr:
                if self._stop_event.is_set():
                    break
                line = raw_line.decode('utf-8', errors='replace').strip()
                if line:
                    self.get_logger().warn(
                        f'[{self._camera_name}] ffmpeg: {line}'
                    )
        except Exception:
            pass  # pipe closed — normal on process exit

    # ── Watchdog loop (background thread) ────────────────────────────────────
    def _watchdog_loop(self):
        """
        Polls time since last successful frame every second.
        If the gap exceeds WATCHDOG_TIMEOUT_S, kills the ffmpeg process.
        The capture loop detects the dead process and restarts it.
        """
        while not self._stop_event.is_set():
            time.sleep(1.0)
            if self._proc is None:
                continue
            elapsed = time.monotonic() - self._last_frame_time
            if elapsed > WATCHDOG_TIMEOUT_S and self._proc.poll() is None:
                self.get_logger().warn(
                    f'[{self._camera_name}] No frame for {elapsed:.1f}s — '
                    f'killing stalled ffmpeg (watchdog)'
                )
                self._proc.kill()

    # ── Capture loop (background thread) ─────────────────────────────────────
    def _capture_loop(self):
        """
        Continuously reads raw BGR frames from the ffmpeg stdout pipe.
        Restarts the ffmpeg subprocess if it exits unexpectedly.

        A fresh stderr drain thread is spawned for each ffmpeg process.

        On pipe close (ffmpeg death or watchdog kill), _latest_frame is
        cleared to None so the publish timer does not repeat stale frames
        during the restart window.
        """
        while not self._stop_event.is_set():
            self.get_logger().info(
                f'[{self._camera_name}] Starting ffmpeg for {self._rtsp_url}'
            )
            self._proc = self._start_ffmpeg()
            self._last_frame_time = time.monotonic()
            # Spawn a fresh stderr drain thread for this process instance.
            # Daemon=True so it does not block node shutdown.
            drain_thread = threading.Thread(
                target=self._stderr_drain_loop,
                args=(self._proc,),
                daemon=True,
            )
            drain_thread.start()

            while not self._stop_event.is_set():
                raw = self._proc.stdout.read(self._frame_bytes)

                if len(raw) != self._frame_bytes:
                    self.get_logger().warn(
                        f'[{self._camera_name}] ffmpeg pipe closed '
                        f'(read {len(raw)} bytes, expected {self._frame_bytes}). '
                        f'Restarting in {RESTART_DELAY_S}s...'
                    )
                    with self._frame_lock:
                        self._latest_frame = None
                    break

                frame = np.frombuffer(raw, dtype=np.uint8).reshape(
                    (self._frame_height, self._frame_width, 3))

                self._last_frame_time = time.monotonic()  # reset watchdog
                with self._frame_lock:
                    self._latest_frame = frame

            # Clean up dead process before restarting.
            # drain_thread exits naturally when stderr pipe closes.
            if self._proc and self._proc.poll() is None:
                self._proc.terminate()
                self._proc.wait(timeout=3)

            if not self._stop_event.is_set():
                time.sleep(RESTART_DELAY_S)

    # ── Timer callback (ROS2 executor) ────────────────────────────────────────
    def _timer_callback(self):
        with self._frame_lock:
            if self._latest_frame is None:
                return  # Stream not yet delivering frames, or restarting
            frame = self._latest_frame.copy()

        stamp = self.get_clock().now().to_msg()

        # ── Raw image ─────────────────────────────────────────────────────────
        raw_msg                  = Image()
        raw_msg.header.stamp     = stamp
        raw_msg.header.frame_id  = self._camera_name
        raw_msg.height           = self._frame_height
        raw_msg.width            = self._frame_width
        raw_msg.encoding         = 'bgr8'
        raw_msg.step             = self._frame_width * 3
        raw_msg.data             = frame.tobytes()
        self._pub_raw.publish(raw_msg)

        # ── Compressed image (JPEG) ───────────────────────────────────────────
        encode_params = [cv2.IMWRITE_JPEG_QUALITY, self._jpeg_quality]
        ret, jpeg = cv2.imencode('.jpg', frame, encode_params)
        if ret:
            comp_msg                 = CompressedImage()
            comp_msg.header.stamp    = stamp
            comp_msg.header.frame_id = self._camera_name
            comp_msg.format          = 'jpeg'
            comp_msg.data            = jpeg.tobytes()
            self._pub_compressed.publish(comp_msg)

    # ── Cleanup ───────────────────────────────────────────────────────────────
    def destroy_node(self):
        self._stop_event.set()
        if self._proc and self._proc.poll() is None:
            self._proc.terminate()
            self._proc.wait(timeout=3)
        self._capture_thread.join(timeout=5.0)
        self._watchdog_thread.join(timeout=3.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RtspCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
