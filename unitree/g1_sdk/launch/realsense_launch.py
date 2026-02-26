"""
RealSense D435i launch file for G1 robot.

Starts the RealSense camera node and publishes the topics needed
by box_detector.py:

  /camera/color/image_raw                   — RGB image 1280x720 @ 30fps
  /camera/color/camera_info                 — intrinsics
  /camera/aligned_depth_to_color/image_raw  — depth aligned to color (mm, uint16)

Usage:
  ros2 launch g1_sdk realsense_launch.py

Optional args:
  ros2 launch g1_sdk realsense_launch.py color_fps:=15
  ros2 launch g1_sdk realsense_launch.py enable_pointcloud:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument(
            "color_width",  default_value="1280",
            description="Color stream width"
        ),
        DeclareLaunchArgument(
            "color_height", default_value="720",
            description="Color stream height"
        ),
        DeclareLaunchArgument(
            "color_fps",    default_value="30",
            description="Color stream FPS (30 / 15 / 6)"
        ),
        DeclareLaunchArgument(
            "depth_width",  default_value="1280",
            description="Depth stream width"
        ),
        DeclareLaunchArgument(
            "depth_height", default_value="720",
            description="Depth stream height"
        ),
        DeclareLaunchArgument(
            "depth_fps",    default_value="30",
            description="Depth stream FPS"
        ),
        DeclareLaunchArgument(
            "enable_pointcloud", default_value="false",
            description="Enable /camera/depth/color/points topic"
        ),

        Node(
            package="realsense2_camera",
            executable="realsense2_camera_node",
            name="camera",
            namespace="camera",
            output="screen",
            parameters=[{
                # Force USB reset on startup — fixes "Device or resource busy" errors
                "initial_reset":            True,

                # --- Color stream ---
                "enable_color":             True,
                "rgb_camera.color_profile": "1280x720x30",

                # --- Depth stream (lower res to reduce USB bandwidth pressure) ---
                "enable_depth":             True,
                "depth_module.depth_profile": "848x480x30",

                # --- Align depth to color (required by box_detector) ---
                "align_depth.enable":       True,

                # --- IMU (not needed for box detection) ---
                "enable_accel":             False,
                "enable_gyro":              False,

                # --- Point cloud (off by default, saves bandwidth) ---
                "pointcloud.enable":        LaunchConfiguration("enable_pointcloud"),

                # --- Misc ---
                "enable_infra1":            False,
                "enable_infra2":            False,
            }],
            # Remap to the topic names box_detector.py expects
            remappings=[
                ("/camera/camera/color/image_raw",
                 "/camera/color/image_raw"),
                ("/camera/camera/color/camera_info",
                 "/camera/color/camera_info"),
                ("/camera/camera/aligned_depth_to_color/image_raw",
                 "/camera/aligned_depth_to_color/image_raw"),
            ],
        ),

    ])
