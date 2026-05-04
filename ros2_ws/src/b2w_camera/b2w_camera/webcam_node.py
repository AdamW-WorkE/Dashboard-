"""
webcam_node.py
==============
Reads frames from a local webcam and publishes them to
/camera/image_raw (sensor_msgs/Image) at a configurable FPS.

Also publishes /camera/image_raw/compressed (sensor_msgs/CompressedImage)
as JPEG for efficient bag recording.

This node is the development stand-in for the robot's SDK2 camera bridge.
The topic name and message format are identical to what the real bridge
will publish, so the inference node requires zero changes when swapping
this out on the robot.
"""

import threading

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CompressedImage


class WebcamNode(Node):
    def __init__(self):
        super().__init__('webcam_node')

        # ── Parameters ────────────────────────────────────────────────────────
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('publish_fps', 15.0)
        self.declare_parameter('jpeg_quality', 70)

        camera_index  = self.get_parameter('camera_index').value
        publish_fps   = self.get_parameter('publish_fps').value
        self._jpeg_quality = self.get_parameter('jpeg_quality').value

        # ── Open webcam ───────────────────────────────────────────────────────
        self._cap = cv2.VideoCapture(camera_index)
        if not self._cap.isOpened():
            self.get_logger().error(f'Cannot open camera at index {camera_index}')
            raise RuntimeError('Camera not available')

        self.get_logger().info(f'Camera {camera_index} opened successfully.')

        # ── Shared frame buffer ───────────────────────────────────────────────
        # The capture thread writes here; the timer callback reads from here.
        # A lock prevents a torn read (partial frame) if both access it
        # simultaneously.
        self._latest_frame = None
        self._frame_lock   = threading.Lock()

        # ── Background capture thread ─────────────────────────────────────────
        # Runs cap.read() in a tight loop independently of the ROS2 executor.
        # This means the executor never blocks waiting for USB frame delivery.
        self._stop_event = threading.Event()
        self._capture_thread = threading.Thread(
            target=self._capture_loop, daemon=True)
        self._capture_thread.start()

        # ── Publishers ────────────────────────────────────────────────────────
        self._pub_raw = self.create_publisher(Image, '/camera/image_raw', 10)
        self._pub_compressed = self.create_publisher(
            CompressedImage, '/camera/image_raw/compressed', 10)

        # ── Timer drives the publish loop ─────────────────────────────────────
        period = 1.0 / publish_fps
        self._timer = self.create_timer(period, self._timer_callback)

        self.get_logger().info(
            f'Publishing /camera/image_raw at {publish_fps} FPS '
            f'(JPEG quality: {self._jpeg_quality}).'
        )

    # ── Capture loop (runs in background thread) ──────────────────────────────
    def _capture_loop(self):
        while not self._stop_event.is_set():
            ret, frame = self._cap.read()
            if not ret:
                self.get_logger().warn('Failed to read frame from camera.')
                continue
            with self._frame_lock:
                self._latest_frame = frame

    # ── Timer callback (runs in ROS2 executor) ────────────────────────────────
    def _timer_callback(self):
        with self._frame_lock:
            if self._latest_frame is None:
                return  # No frame yet — camera still initialising
            frame = self._latest_frame

        stamp = self.get_clock().now().to_msg()

        # ── Raw image ─────────────────────────────────────────────────────────
        raw_msg = Image()
        raw_msg.header.stamp    = stamp
        raw_msg.header.frame_id = 'camera'
        raw_msg.height          = frame.shape[0]
        raw_msg.width           = frame.shape[1]
        raw_msg.encoding        = 'bgr8'
        raw_msg.step            = frame.shape[1] * 3
        raw_msg.data            = frame.tobytes()
        self._pub_raw.publish(raw_msg)

        # ── Compressed image (JPEG) ───────────────────────────────────────────
        # encode_params sets JPEG quality — lower = smaller file, more artefacts
        encode_params = [cv2.IMWRITE_JPEG_QUALITY, self._jpeg_quality]
        ret, jpeg = cv2.imencode('.jpg', frame, encode_params)
        if ret:
            comp_msg = CompressedImage()
            comp_msg.header.stamp    = stamp
            comp_msg.header.frame_id = 'camera'
            comp_msg.format          = 'jpeg'
            comp_msg.data            = jpeg.tobytes()
            self._pub_compressed.publish(comp_msg)

    def destroy_node(self):
        self._stop_event.set()
        self._capture_thread.join(timeout=2.0)
        if self._cap.isOpened():
            self._cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WebcamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()