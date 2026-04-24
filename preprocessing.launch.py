import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='sensor_preprocessing',
            executable='scan_to_pointcloud',
            name='scan_to_pointcloud',
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        ),
        Node(
            package='sensor_preprocessing',
            executable='image_preprocessor',
            name='image_preprocessor',
            parameters=[{
                'use_sim_time': use_sim_time,
                'input_topic':  '/camera/image_raw',
                'output_topic': '/preprocessed/image_raw',
            }],
            output='screen',
        ),
    ])
