"""
dev.launch.py
=============
Development launch file for the B2W patrol dashboard.
Starts all nodes with dual RTSP camera input (front + back) and CPU inference.

Camera sources:
  front_camera_node    — rtsp://192.168.123.165:8554/front   → /front/image_raw
  back_camera_node     — rtsp://192.168.123.165:8554/back    → /back/image_raw
  external_camera_node — rtsp://admin:***@192.168.123.135:554/stream1 → /external/image_raw

Inference (single node, all cameras):
  inference_node — round-robin YOLO+ByteTrack across front/back/external
                   ~1.67 FPS per camera at default inference_fps=5.0
                   Publishes /{camera}/annotated, /{camera}/detections, /alerts

Web server subscribes to all annotated streams and serves the dashboard.

Bag recording is managed by bag_recorder_node which handles:
  - Automatic file rotation (default: every 60s for dev, 3600s for production)
  - Retention cleanup (default: keep 3 days)
  - Clean shutdown with proper metadata.yaml writing

Usage:
    ros2 launch b2w_bringup dev.launch.py

Optional overrides:
    ros2 launch b2w_bringup dev.launch.py inference_fps:=9.0
    ros2 launch b2w_bringup dev.launch.py record:=false
    ros2 launch b2w_bringup dev.launch.py bag_duration:=3600
    ros2 launch b2w_bringup dev.launch.py retention_days:=7
    ros2 launch b2w_bringup dev.launch.py device:=GPU

RTSP URLs:
  Front:    rtsp://192.168.123.165:8554/front
  Back:     rtsp://192.168.123.165:8554/back
  External: rtsp://admin:Work3robotics%40C93A@192.168.123.135:554/stream1
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # ── Launch arguments ───────────────────────────────────────────────────
    publish_fps_arg = DeclareLaunchArgument(
        'publish_fps', default_value='5.0',
        description='Camera publish rate in FPS'
    )
    inference_fps_arg = DeclareLaunchArgument(
        'inference_fps', default_value='5.0',
        description='YOLO inference timer rate (shared across all cameras)'
    )
    confidence_arg = DeclareLaunchArgument(
        'confidence', default_value='0.65',
        description='YOLO detection confidence threshold'
    )
    device_arg = DeclareLaunchArgument(
        'device', default_value='CPU',
        description='OpenVINO inference device: CPU or GPU'
    )
    web_port_arg = DeclareLaunchArgument(
        'web_port', default_value='8000',
        description='Web dashboard port'
    )
    record_arg = DeclareLaunchArgument(
        'record', default_value='true',
        description='Enable bag recording (true/false)'
    )
    bag_duration_arg = DeclareLaunchArgument(
        'bag_duration', default_value='60',
        description='Bag segment duration in seconds (60 for dev, 3600 for production)'
    )
    retention_days_arg = DeclareLaunchArgument(
        'retention_days', default_value='3.0',
        description='How many days of bag recordings to retain before deletion'
    )

    # ── Model path ─────────────────────────────────────────────────────────
    model_path = os.path.join(
        os.path.expanduser('~'), 'b2w_patrol', 'config', 'yolo26n_openvino_model'
    )

    # ── RTSP URLs ──────────────────────────────────────────────────────────
    FRONT_RTSP    = 'rtsp://192.168.123.165:8554/front'
    BACK_RTSP     = 'rtsp://192.168.123.165:8554/back'
    EXTERNAL_RTSP = 'rtsp://admin:Work3robotics%40C93A@192.168.123.135:554/stream1'

    # ═══════════════════════════════════════════════════════════════════════
    # CAMERA NODES
    # ═══════════════════════════════════════════════════════════════════════
    front_camera_node = Node(
        package='b2w_camera',
        executable='rtsp_camera_node',
        name='front_camera_node',
        parameters=[{
            'rtsp_url':    FRONT_RTSP,
            'camera_name': 'front',
            'publish_fps': LaunchConfiguration('publish_fps'),
            'jpeg_quality': 70,
        }],
        output='screen',
    )

    back_camera_node = Node(
        package='b2w_camera',
        executable='rtsp_camera_node',
        name='back_camera_node',
        parameters=[{
            'rtsp_url':    BACK_RTSP,
            'camera_name': 'back',
            'publish_fps': LaunchConfiguration('publish_fps'),
            'jpeg_quality': 70,
        }],
        output='screen',
    )

    external_camera_node = Node(
        package='b2w_camera',
        executable='rtsp_camera_node',
        name='external_camera_node',
        parameters=[{
            'rtsp_url':    EXTERNAL_RTSP,
            'camera_name': 'external',
            'publish_fps': LaunchConfiguration('publish_fps'),
            'jpeg_quality': 70,
        }],
        output='screen',
    )

    # ═══════════════════════════════════════════════════════════════════════
    # INFERENCE NODE (single instance, all cameras)
    # ═══════════════════════════════════════════════════════════════════════
    inference_node = Node(
        package='b2w_inference',
        executable='inference_node',
        name='inference_node',
        parameters=[{
            'camera_names':  'front,back,external',
            'model_path':    model_path,
            'inference_fps': LaunchConfiguration('inference_fps'),
            'confidence':    LaunchConfiguration('confidence'),
            'device':        LaunchConfiguration('device'),
            'imgsz':         320,
            'jpeg_quality':  80,
        }],
        output='screen',
    )

    # ═══════════════════════════════════════════════════════════════════════
    # WEB SERVER
    # ═══════════════════════════════════════════════════════════════════════
    web_server_node = Node(
        package='b2w_web_server',
        executable='web_server_node',
        name='web_server_node',
        parameters=[{
            'port': LaunchConfiguration('web_port'),
        }],
        output='screen',
    )

    # ═══════════════════════════════════════════════════════════════════════
    # BAG RECORDER
    # ═══════════════════════════════════════════════════════════════════════
    bag_recorder_node = Node(
        package='b2w_bringup',
        executable='bag_recorder_node',
        name='bag_recorder_node',
        parameters=[{
            'record':               LaunchConfiguration('record'),
            'bag_duration_seconds': LaunchConfiguration('bag_duration'),
            'retention_days':       LaunchConfiguration('retention_days'),
        }],
        output='screen',
    )

    return LaunchDescription([
        # Arguments
        publish_fps_arg,
        inference_fps_arg,
        confidence_arg,
        device_arg,
        web_port_arg,
        record_arg,
        bag_duration_arg,
        retention_days_arg,

        # Front camera — starts immediately
        front_camera_node,

        # Single inference node — starts immediately (handles all cameras)
        # Skips cameras with no frame yet, so staggered camera startup is fine
        inference_node,

        # Back camera — starts after 5s
        TimerAction(period=5.0, actions=[back_camera_node]),

        # External camera — starts after 10s
        TimerAction(period=10.0, actions=[external_camera_node]),

        # Web + recording
        web_server_node,
        bag_recorder_node,
    ])
