"""
inference_node.py
=================
Multi-camera inference node. Loads YOLO once, runs round-robin inference
across all configured cameras. Each camera gets its own ByteTrack tracker,
subscriber, publishers, pre/post alert buffer, and alert suppression state.

Topic naming is identical to the previous single-camera design:
  /{camera}/image_raw  → /{camera}/annotated
                       → /{camera}/annotated/compressed
                       → /{camera}/detections
                       → /alerts  (shared, all cameras)

Effective per-camera inference rate = inference_fps / num_cameras
  e.g. 5 fps / 3 cameras ≈ 1.67 fps per camera

Tracker isolation:
  ByteTrack state lives in model.predictor.trackers[0].
  Before each inference call we swap in the target camera's tracker;
  after the call we swap it back out. This gives each camera stable,
  independent track IDs without loading multiple model instances.

Design decisions:
  - OpenVINO backend only — no CUDA dependency, matches robot hardware
  - Round-robin: one camera processed per timer tick
  - Skips cameras with no frame available (node not yet publishing)
  - All alert/clip logic is identical to single-camera design, scoped per camera
  - Rolling pre-alert buffer per camera — O(1) deque operations
  - Alert suppression: track_id layer + cooldown layer
  - Clip writing is off-thread (daemon thread per clip)
"""

import collections
import copy
import datetime
import json
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from ultralytics import YOLO

from b2w_common.alert_db import insert_alert


DEFAULT_ALERT_CLASSES = {'person', 'animal', 'fire', 'smoke'}


class CameraState:
    """
    All per-camera mutable state. One instance per camera name.

    Holds:
      - Latest received frame (None until first message arrives)
      - ROS2 subscriber and publishers
      - ByteTrack tracker reference (swapped in/out of model.predictor)
      - Pre/post alert rolling buffer and collection state
      - Alert suppression: alerted track IDs + cooldown wall time
    """

    def __init__(
        self,
        camera_name:    str,
        node:           Node,
        inference_fps:  float,
        pre_secs:       float,
        post_secs:      float,
        cooldown_secs:  float,
        jpeg_quality:   int,
        alert_classes:  set,
    ):
        self.name          = camera_name
        self._node         = node
        self._jpeg_quality = jpeg_quality
        self._alert_classes = alert_classes
        self._cooldown_secs = cooldown_secs
        self._inference_fps = inference_fps

        # Latest frame — written by subscriber callback, read by inference timer
        self.latest_frame: np.ndarray | None = None
        self.latest_header = None

        # ByteTrack tracker — set during warmup, swapped around model.track()
        self.tracker = None

        # ── Pre/post alert buffer ─────────────────────────────────────────────
        pre_buffer_len   = int(pre_secs * inference_fps)
        self._pre_buffer = collections.deque(maxlen=pre_buffer_len)

        self._post_secs           = post_secs
        self._alert_active        = False
        self._post_frames         = []
        self._post_frames_target  = int(post_secs * inference_fps)
        self._alert_trigger_class      = None
        self._alert_trigger_ts         = None
        self._alert_trigger_confidence = None

        # ── Alert suppression ─────────────────────────────────────────────────
        self._alerted_track_ids: set[int] = set()
        self._cooldown_until: float = 0.0

        # ── Clip output dir ───────────────────────────────────────────────────
        self._clips_dir = os.path.join(
            os.path.expanduser('~'), 'b2w_patrol', 'clips'
        )
        os.makedirs(self._clips_dir, exist_ok=True)

        # ── Publishers ────────────────────────────────────────────────────────
        self.det_pub = node.create_publisher(
            String, f'/{camera_name}/detections', 10
        )
        self.ann_compressed_pub = node.create_publisher(
            CompressedImage, f'/{camera_name}/annotated/compressed', 10
        )

        # ── Subscriber ────────────────────────────────────────────────────────
        self.sub = node.create_subscription(
            Image,
            f'/{camera_name}/image_raw',
            self._image_callback,
            1,  # depth=1: always drop stale frames
        )

        node.get_logger().info(f'[{camera_name}] CameraState initialised.')

    def _image_callback(self, msg) -> None:
        """Store latest frame. Called from ROS2 executor thread."""
        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(
            msg.height, msg.width, -1
        )
        if msg.encoding == 'rgb8':
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        self.latest_frame  = frame
        self.latest_header = msg.header

    def process(
        self,
        model,
        device:     str,
        confidence: float,
        imgsz:      int,
        alert_pub,  # shared /alerts publisher
    ) -> None:
        """
        Run one inference cycle on the latest frame.

        Called from the inference timer — single thread, no locks needed.
        Swaps tracker in/out of model.predictor before/after the call.
        """
        frame  = self.latest_frame
        header = self.latest_header

        if frame is None:
            return  # no frame yet — node may not be up yet

        # ── Tracker swap in ───────────────────────────────────────────────────
        model.predictor.trackers[0] = self.tracker

        # ── Inference ─────────────────────────────────────────────────────────
        results = model.track(
            frame,
            persist=True,
            device=device,
            conf=confidence,
            imgsz=imgsz,
            verbose=False,
        )

        # ── Tracker swap out ──────────────────────────────────────────────────
        self.tracker = model.predictor.trackers[0]

        result    = results[0]
        annotated = result.plot()

        # ── Build detection payload ───────────────────────────────────────────
        detections       = []
        active_track_ids = set()

        for box in result.boxes:
            class_id   = int(box.cls[0])
            class_name = model.names[class_id]
            track_id   = int(box.id[0]) if box.id is not None else None

            if track_id is not None:
                active_track_ids.add(track_id)

            detections.append({
                'class':      class_name,
                'confidence': round(float(box.conf[0]), 3),
                'bbox':       [round(float(v), 1) for v in box.xyxy[0].tolist()],
                'track_id':   track_id,
            })

        # Prune dropped track IDs from suppression set
        self._alerted_track_ids &= active_track_ids

        # ── Publish detections ────────────────────────────────────────────────
        payload = {
            'timestamp':  header.stamp.sec + header.stamp.nanosec * 1e-9,
            'camera':     self.name,
            'detections': detections,
        }
        det_msg      = String()
        det_msg.data = json.dumps(payload)
        self.det_pub.publish(det_msg)

        # ── Alert / clip buffer logic ─────────────────────────────────────────
        wall_ts = datetime.datetime.now().isoformat(timespec='milliseconds')

        if self._alert_active:
            self._post_frames.append(annotated.copy())

            if len(self._post_frames) >= self._post_frames_target:
                pre_snapshot  = list(self._pre_buffer)
                post_snapshot = list(self._post_frames)
                trigger_class = self._alert_trigger_class
                trigger_ts    = self._alert_trigger_ts
                trigger_conf  = self._alert_trigger_confidence

                self._alert_active             = False
                self._post_frames              = []
                self._alert_trigger_class      = None
                self._alert_trigger_ts         = None
                self._alert_trigger_confidence = None
                self._cooldown_until = time.time() + self._cooldown_secs

                self._node.get_logger().info(
                    f'[{self.name}] Post-alert window closed. '
                    f'Cooldown {self._cooldown_secs}s.'
                )

                threading.Thread(
                    target=self._write_clip,
                    args=(pre_snapshot, post_snapshot,
                          trigger_class, trigger_ts, trigger_conf),
                    daemon=True,
                ).start()
        else:
            self._pre_buffer.append(annotated.copy())
            alert_det = self._find_alert_detection(detections)

            if alert_det:
                class_name = alert_det['class']
                confidence = alert_det['confidence']
                track_id   = alert_det['track_id']

                self._node.get_logger().warn(
                    f'[{self.name}] ALERT — {class_name.upper()} '
                    f'(conf={confidence}, track_id={track_id})'
                )

                if track_id is not None:
                    self._alerted_track_ids.add(track_id)

                alert_payload = {
                    'timestamp':  wall_ts,
                    'camera':     self.name,
                    'class_name': class_name,
                    'confidence': confidence,
                    'track_id':   track_id,
                }
                alert_msg      = String()
                alert_msg.data = json.dumps(alert_payload)
                alert_pub.publish(alert_msg)

                self._alert_active             = True
                self._post_frames              = []
                self._alert_trigger_class      = class_name
                self._alert_trigger_ts         = wall_ts
                self._alert_trigger_confidence = confidence

        # ── Publish annotated frame (compressed JPEG only) ────────────────────
        encode_params = [cv2.IMWRITE_JPEG_QUALITY, self._jpeg_quality]
        ret, jpeg = cv2.imencode('.jpg', annotated, encode_params)
        if ret:
            comp_msg        = CompressedImage()
            comp_msg.header = header
            comp_msg.format = 'jpeg'
            comp_msg.data   = jpeg.tobytes()
            self.ann_compressed_pub.publish(comp_msg)

        if detections:
            self._node.get_logger().info(
                f'[{self.name}] Detected: {[d["class"] for d in detections]}'
            )

    def _find_alert_detection(self, detections: list) -> dict | None:
        if time.time() < self._cooldown_until:
            return None
        for d in detections:
            if d['class'] not in self._alert_classes:
                continue
            track_id = d.get('track_id')
            if track_id is None:
                continue
            if track_id not in self._alerted_track_ids:
                return d
        return None

    def _write_clip(
        self,
        pre_frames:  list,
        post_frames: list,
        trigger_class: str,
        trigger_ts:    str,
        trigger_conf:  float,
    ) -> None:
        all_frames = pre_frames + post_frames
        if not all_frames:
            self._node.get_logger().warn(
                f'[{self.name}] _write_clip called with no frames — skipping.'
            )
            return

        h, w     = all_frames[0].shape[:2]
        ts_safe  = trigger_ts.replace(':', '').replace('.', '').replace('-', '')[:15]
        filename = f'clip_{ts_safe}_{self.name}_{trigger_class}.avi'
        filepath = os.path.join(self._clips_dir, filename)

        fourcc = cv2.VideoWriter_fourcc(*'MJPG')
        writer = cv2.VideoWriter(
            filepath, fourcc, self._inference_fps, (w, h)
        )

        if not writer.isOpened():
            self._node.get_logger().error(
                f'[{self.name}] VideoWriter failed to open: {filepath}'
            )
            return

        for f in all_frames:
            writer.write(f)
        writer.release()

        self._node.get_logger().info(
            f'[{self.name}] Clip saved: {filepath} '
            f'({len(all_frames)} frames)'
        )

        try:
            insert_alert(
                timestamp=trigger_ts,
                camera_name=self.name,
                class_name=trigger_class,
                confidence=trigger_conf,
                clip_path=filepath,
            )
        except Exception as e:
            self._node.get_logger().error(
                f'[{self.name}] Failed to write alert to DB: {e}'
            )


# ── Main node ─────────────────────────────────────────────────────────────────

class InferenceNode(Node):
    def __init__(self):
        super().__init__('inference_node')

        # ── Parameters ────────────────────────────────────────────────────────
        self.declare_parameter('model_path', 'config/yolo26n_openvino_model')
        self.declare_parameter('camera_names', 'front,back,external')
        self.declare_parameter('inference_fps', 5.0)
        self.declare_parameter('confidence', 0.65)
        self.declare_parameter('device', 'CPU')
        self.declare_parameter('imgsz', 320)
        self.declare_parameter('jpeg_quality', 80)
        self.declare_parameter('alert_classes', 'person,animal,fire,smoke')
        self.declare_parameter('pre_alert_seconds', 10.0)
        self.declare_parameter('post_alert_seconds', 10.0)
        self.declare_parameter('post_alert_cooldown_seconds', 30.0)

        model_path      = self.get_parameter('model_path').value
        camera_names_raw = self.get_parameter('camera_names').value
        inference_fps   = self.get_parameter('inference_fps').value
        confidence      = self.get_parameter('confidence').value
        device          = self.get_parameter('device').value
        imgsz           = self.get_parameter('imgsz').value
        jpeg_quality    = self.get_parameter('jpeg_quality').value
        alert_classes_raw = self.get_parameter('alert_classes').value
        pre_secs        = float(self.get_parameter('pre_alert_seconds').value)
        post_secs       = float(self.get_parameter('post_alert_seconds').value)
        cooldown_secs   = float(self.get_parameter('post_alert_cooldown_seconds').value)

        self._confidence = confidence
        self._device     = device
        self._imgsz      = imgsz

        camera_names = [c.strip() for c in camera_names_raw.split(',') if c.strip()]
        num_cameras  = len(camera_names)

        alert_classes = {
            c.strip() for c in alert_classes_raw.split(',') if c.strip()
        } if alert_classes_raw else DEFAULT_ALERT_CLASSES

        # ── Load model ────────────────────────────────────────────────────────
        self.get_logger().info(
            f'Loading model from {model_path} on {device}...'
        )
        try:
            self.model = YOLO(model_path, task='detect')
        except Exception as e:
            self.get_logger().error(f'Failed to load model: {e}')
            raise

        # ── Shared alert publisher ─────────────────────────────────────────────
        self._alert_pub = self.create_publisher(String, '/alerts', 10)

        # ── Initialise per-camera state ────────────────────────────────────────
        self._cameras: list[CameraState] = []

        for cam_name in camera_names:
            cam = CameraState(
                camera_name=cam_name,
                node=self,
                inference_fps=inference_fps,
                pre_secs=pre_secs,
                post_secs=post_secs,
                cooldown_secs=cooldown_secs,
                jpeg_quality=jpeg_quality,
                alert_classes=alert_classes,
            )
            self._cameras.append(cam)

        # ── Warmup — single call creates model.predictor and trackers[0] ──────
        dummy = np.zeros((imgsz, imgsz, 3), dtype=np.uint8)
        self.model.track(
            dummy, persist=True, device=device, imgsz=imgsz, verbose=False
        )
        self.get_logger().info('Model warmed up.')

        # Deep-copy the fresh tracker for each camera so they start with
        # identical but fully isolated ByteTrack state.
        for cam in self._cameras:
            cam.tracker = copy.deepcopy(self.model.predictor.trackers[0])
            self.get_logger().info(f'[{cam.name}] Tracker initialised.')

        # Round-robin index — advances by 1 each timer tick
        self._camera_index = 0

        # ── Inference timer ───────────────────────────────────────────────────
        timer_period = 1.0 / inference_fps
        self.create_timer(timer_period, self._inference_tick)

        self.get_logger().info(
            f'Inference node ready — {inference_fps} FPS timer, '
            f'{num_cameras} cameras ({", ".join(camera_names)}), '
            f'~{inference_fps / num_cameras:.2f} FPS per camera, '
            f'confidence {confidence}, imgsz={imgsz}, device={device}'
        )

    def _inference_tick(self) -> None:
        """
        Process one camera per tick, round-robin.

        Advances the index regardless of whether the camera had a frame,
        so a stalled camera doesn't starve others.
        """
        cam = self._cameras[self._camera_index]
        self._camera_index = (self._camera_index + 1) % len(self._cameras)

        cam.process(
            model=self.model,
            device=self._device,
            confidence=self._confidence,
            imgsz=self._imgsz,
            alert_pub=self._alert_pub,
        )


def main(args=None):
    rclpy.init(args=args)
    node = InferenceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()