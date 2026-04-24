"""
fusion.launch.py
─────────────────
Lance sensor_preprocessing + fusion_node UNIQUEMENT.
Gazebo doit déjà tourner (robot_description gazebo.launch.py).
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    fusion_pkg = get_package_share_directory('lidar_camera_fusion')
    prep_pkg   = get_package_share_directory('sensor_preprocessing')
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    preprocessing = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(prep_pkg, 'launch', 'preprocessing.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    fusion = Node(
        package='lidar_camera_fusion',
        executable='fusion_node',
        name='fusion_node',
        output='screen',
        parameters=[
            os.path.join(fusion_pkg, 'config', 'fusion.yaml'),
            {'use_sim_time': use_sim_time},
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        preprocessing,
        fusion,
    ])
