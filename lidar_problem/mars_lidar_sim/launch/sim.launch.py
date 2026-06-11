"""Launch file for Mars LiDAR simulation.

Launches:
  1. Gazebo Harmonic with mars.sdf world
  2. Robot state publisher (URDF)
  3. Spawn the rover in Gazebo
  4. ros_gz_bridge for topic bridging
  5. RViz2
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    ExecuteProcess,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg_dir = get_package_share_directory('mars_lidar_sim')
    gz_sim_pkg = get_package_share_directory('ros_gz_sim')

    # ── Paths ────────────────────────────────────────────
    world_file = os.path.join(pkg_dir, 'worlds', 'mars.sdf')
    xacro_file = os.path.join(pkg_dir, 'urdf', 'rover.urdf.xacro')
    rviz_cfg   = os.path.join(pkg_dir, 'rviz', 'config.rviz')
    bridge_cfg = os.path.join(pkg_dir, 'config', 'gz_bridge.yaml')

    # Parse xacro → URDF string
    robot_description = xacro.process_file(xacro_file).toxml()

    # ── Set GZ_SIM_RESOURCE_PATH so Gazebo can find our models ──
    models_path = os.path.join(pkg_dir, 'models')
    set_gz_resource = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=models_path + ':' + os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    )

    # ── 1. Gazebo Sim ────────────────────────────────────
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_sim_pkg, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': f'-r {world_file}',
        }.items(),
    )

    # ── 2. Robot State Publisher ─────────────────────────
    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}],
    )

    # ── 3. Spawn rover in Gazebo ─────────────────────────
    spawn_rover = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'mars_rover',
            '-topic', '/robot_description',
            '-x', '20', '-y', '10', '-z', '16.0',
        ],
        output='screen',
    )

    # ── 4. ROS ↔ Gazebo Bridge ───────────────────────────
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '--ros-args', '-p',
            f'config_file:={bridge_cfg}',
        ],
        output='screen',
    )

    # ── 5. RViz2 ─────────────────────────────────────────
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_cfg],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        set_gz_resource,
        gz_sim,
        robot_state_pub,
        spawn_rover,
        bridge,
        rviz,
    ])
