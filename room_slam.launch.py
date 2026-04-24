"""
room_slam.launch.py
────────────────────
Lance tout le pipeline :
  1. Gazebo avec la salle room.sdf
  2. robot_state_publisher
  3. ros_gz_bridge (topics capteurs)
  4. sensor_preprocessing (scan→cloud, image_proc)
  5. fusion_node (projection LiDAR-caméra + obstacles)
  6. slam_toolbox (cartographie 2D)
  7. RViz2 avec config complète
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                             TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node

def generate_launch_description():
    robot_pkg  = get_package_share_directory('robot_description')
    ros_gz_pkg = get_package_share_directory('ros_gz_sim')
    fusion_pkg = get_package_share_directory('lidar_camera_fusion')
    prep_pkg   = get_package_share_directory('sensor_preprocessing')

    world_file  = os.path.join(robot_pkg, 'worlds', 'room.sdf')
    robot_desc  = Command(['xacro ', os.path.join(robot_pkg, 'urdf', 'robot.urdf.xacro')])
    slam_cfg    = os.path.join(robot_pkg, 'config', 'slam_toolbox.yaml')
    bridge_cfg  = os.path.join(robot_pkg, 'config', 'gz_bridge.yaml')
    fusion_cfg  = os.path.join(fusion_pkg, 'config', 'fusion.yaml')

    # ── 1. Gazebo ─────────────────────────────────────────────────────────
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_pkg, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r -v3 {world_file}'}.items(),
    )

    # ── 2. robot_state_publisher ──────────────────────────────────────────
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
        output='screen',
    )

    # ── 3. Spawn robot ────────────────────────────────────────────────────
    spawn = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-topic', 'robot_description', '-name', 'fusion_bot',
                   '-x', '0.0', '-y', '0.0', '-z', '0.05'],
        output='screen',
    )

    # ── 4. Bridge ─────────────────────────────────────────────────────────
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': bridge_cfg}],
        output='screen',
    )

    # ── 5. sensor_preprocessing ───────────────────────────────────────────
    preprocessing = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(prep_pkg, 'launch', 'preprocessing.launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )

    # ── 6. fusion_node ────────────────────────────────────────────────────
    fusion = Node(
        package='lidar_camera_fusion',
        executable='fusion_node',
        name='fusion_node',
        parameters=[fusion_cfg, {'use_sim_time': True}],
        output='screen',
    )

    # ── 7. SLAM Toolbox ───────────────────────────────────────────────────
    slam = TimerAction(period=5.0, actions=[Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[slam_cfg],
        output='screen',
    )])

    # ── 8. RViz2 ──────────────────────────────────────────────────────────
    rviz_cfg = os.path.join(robot_pkg, 'rviz', 'slam_fusion.rviz')
    rviz = TimerAction(period=6.0, actions=[Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', rviz_cfg] if os.path.exists(rviz_cfg) else [],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )])

    return LaunchDescription([
        gazebo, rsp, spawn, bridge,
        preprocessing, fusion, slam, rviz,
    ])
