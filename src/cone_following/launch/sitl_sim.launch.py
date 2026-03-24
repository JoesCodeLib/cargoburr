"""
sitl_sim.launch.py  —  SITL simulation launch file
────────────────────────────────────────────────────
Starts:
  1. Model installer  — symlinks cone_following_sim models to ~/.simulation-gazebo
  2. ros_gz_bridge    — bridges Gazebo LiDAR topic → ROS2 /livox/lidar
  3. Static TF: base_link → livox_frame  (same -90° yaw as real hardware)
  4. cone_following_node

Prerequisites (start manually before this launch):
  Terminal A:  cd ~/PX4-Autopilot
               PX4_SYS_AUTOSTART=51000 \\
               PX4_GZ_WORLD=cone_course \\
               PX4_SIM_MODEL=rover_ackermann_lidar \\
               make px4_sitl gz_rover_ackermann

  Terminal B:  MicroXRCEAgent udp4 -p 8888

The model installer step copies models into ~/.simulation-gazebo/models/ and
the world into ~/.simulation-gazebo/worlds/ so PX4 can find them.
Pass install_models:=false to skip on subsequent runs.

Gazebo topic → ROS2 bridge
──────────────────────────
The gpu_lidar sensor publishes LaserScan on its <topic> (/livox/lidar) and
PointCloudPacked on <topic>/points (/livox/lidar/points).  The bridge converts
/livox/lidar/points (gz.msgs.PointCloudPacked) and remaps it to:
  /livox/lidar  (sensor_msgs/msg/PointCloud2)
"""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, OpaqueFunction,
                             ExecuteProcess)
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def install_models_action(context, *args, **kwargs):
    """Copy simulation models/world to ~/.simulation-gazebo."""
    sim_share = FindPackageShare('cone_following_sim').find('cone_following_sim')
    gz_home = Path.home() / '.simulation-gazebo'
    (gz_home / 'models').mkdir(parents=True, exist_ok=True)
    (gz_home / 'worlds').mkdir(parents=True, exist_ok=True)

    src_models = Path(sim_share) / 'models'
    src_worlds = Path(sim_share) / 'worlds'

    for model_dir in src_models.iterdir():
        dst = gz_home / 'models' / model_dir.name
        if not dst.exists():
            dst.symlink_to(model_dir.resolve())

    for world_file in src_worlds.iterdir():
        dst = gz_home / 'worlds' / world_file.name
        if not dst.exists():
            dst.symlink_to(world_file.resolve())

    return []


def generate_launch_description():
    pkg = FindPackageShare('cone_following')
    params_file = PathJoinSubstitution([pkg, 'config', 'params.yaml'])

    # SITL params: keep real-hardware params but override simulation-specific ones
    sitl_params = PathJoinSubstitution([pkg, 'config', 'sitl_params.yaml'])

    return LaunchDescription([
        # ── Arguments ────────────────────────────────────────────────────────
        DeclareLaunchArgument(
            'install_models',
            default_value='true',
            description='Symlink sim models into ~/.simulation-gazebo on startup',
        ),
        DeclareLaunchArgument(
            'gz_topic',
            default_value='/rover_ackermann_lidar/lidar_sensor/scan/points',
            description='Gazebo internal LiDAR topic name',
        ),

        # ── Model installer ──────────────────────────────────────────────────
        OpaqueFunction(function=install_models_action),

        # ── Gazebo ↔ ROS2 bridge ─────────────────────────────────────────────
        # The gpu_lidar sensor publishes LaserScan on <topic> and
        # PointCloudPacked on <topic>/points.  Our SDF sets <topic> to
        # /livox/lidar, so the point cloud lives at /livox/lidar/points.
        # We remap the ROS side to /livox/lidar for the cone_following_node.
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='gz_lidar_bridge',
            output='screen',
            arguments=[
                '/livox/lidar/points'
                '@sensor_msgs/msg/PointCloud2'
                '[gz.msgs.PointCloudPacked',
            ],
            remappings=[
                ('/livox/lidar/points', '/livox/lidar'),
            ],
        ),

        # ── Static TF ────────────────────────────────────────────────────────
        # In simulation, the LiDAR model.sdf pose is also -90° yaw so that the
        # simulated rays match the real hardware orientation.  The software
        # correction (lidar_yaw_offset_deg = -90) then works identically.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='lidar_tf',
            arguments=[
                '0.1', '0.0', '0.35', '0.0', '0.0', '-1.5708',
                'base_link',
                'livox_frame',
            ],
        ),

        # ── Cone following node ──────────────────────────────────────────────
        Node(
            package='cone_following',
            executable='cone_following_node',
            name='cone_following_node',
            output='screen',
            parameters=[params_file, sitl_params],
        ),
    ])
