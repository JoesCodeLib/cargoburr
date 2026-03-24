"""
cone_following.launch.py  —  Real hardware launch file
───────────────────────────────────────────────────────
Starts:
  1. Livox ROS2 driver (livox_ros_driver2)  — publishes /livox/lidar
  2. Static TF: base_link → livox_frame     — accounts for 90° right mount
  3. cone_following_node                    — detector + planner + PX4 interface

Prerequisites (run separately before this launch):
  Terminal A:  MicroXRCEAgent serial --dev /dev/ttyUSB0 -b 921600
               (or ethernet: MicroXRCEAgent udp4 -p 8888)
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('cone_following')

    params_file = PathJoinSubstitution([pkg, 'config', 'params.yaml'])

    return LaunchDescription([
        # ── Arguments ────────────────────────────────────────────────────────
        DeclareLaunchArgument(
            'livox_config',
            default_value='',
            description='Path to Livox driver JSON config (optional)',
        ),

        # ── Static TF: base_link → livox_frame ───────────────────────────────
        # LiDAR is mounted turned 90° to the right (cable constraint).
        # Translation: approximately 0.1 m forward, 0.0 m lateral, 0.5 m up.
        # Adjust x/y/z offsets after physically measuring the mount position.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='lidar_tf',
            arguments=[
                # x    y    z    roll  pitch  yaw
                '0.1', '0.0', '0.5', '0.0', '0.0', '-1.5708',
                'base_link',   # parent frame
                'livox_frame', # child frame
            ],
        ),

        # ── Livox ROS2 driver ────────────────────────────────────────────────
        # Publishes /livox/lidar (sensor_msgs/PointCloud2)
        Node(
            package='livox_ros_driver2',
            executable='livox_ros_driver2_node',
            name='livox_driver',
            output='screen',
            parameters=[{
                'xfer_format': 0,        # 0 = PointCloud2, 1 = CustomMsg
                'multi_topic': 0,
                'data_src': 0,           # 0 = real LiDAR
                'publish_freq': 10.0,    # Hz; Mid360 effective scan rate
                'output_data_type': 0,
                'frame_id': 'livox_frame',
                'user_config_path': LaunchConfiguration('livox_config'),
            }],
        ),

        # ── Cone following node ──────────────────────────────────────────────
        Node(
            package='cone_following',
            executable='cone_following_node',
            name='cone_following_node',
            output='screen',
            parameters=[params_file],
        ),
    ])
