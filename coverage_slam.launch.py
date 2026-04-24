import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node

def generate_launch_description():
    robot_pkg  = get_package_share_directory('robot_description')
    ros_gz_pkg = get_package_share_directory('ros_gz_sim')
    fusion_pkg = get_package_share_directory('lidar_camera_fusion')
    prep_pkg   = get_package_share_directory('sensor_preprocessing')
    cov_pkg    = get_package_share_directory('coverage_navigator')

    world_file = os.path.expanduser('~/fusion_ws2/src/robot_description/worlds/colored_room.sdf')
    robot_desc = Command(['xacro ', os.path.join(robot_pkg, 'urdf', 'robot.urdf.xacro')])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_pkg, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r -v3 {world_file}'}.items(),
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
        output='screen',
    )

    spawn = TimerAction(period=8.0, actions=[Node(
        package='ros_gz_sim', executable='create',
        arguments=['-topic', 'robot_description', '-name', 'fusion_bot',
                   '-x', '0.0', '-y', '0.0', '-z', '0.05', '-Y', '0.0'],
        output='screen',
    )])

    bridge = TimerAction(period=9.0, actions=[Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': os.path.join(robot_pkg, 'config', 'gz_bridge.yaml')}],
        output='screen',
    )])

    preprocessing = TimerAction(period=10.0, actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(prep_pkg, 'launch', 'preprocessing.launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items(),
        )
    ])

    fusion = TimerAction(period=10.0, actions=[Node(
        package='lidar_camera_fusion', executable='fusion_node',
        parameters=[os.path.join(fusion_pkg, 'config', 'fusion.yaml'),
                    {'use_sim_time': True}],
        output='screen',
    )])

    slam = TimerAction(period=11.0, actions=[Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[os.path.join(robot_pkg, 'config', 'slam_toolbox.yaml')],
        output='screen',
    )])

    coverage = TimerAction(period=14.0, actions=[Node(
        package='coverage_navigator', executable='coverage_node',
        name='coverage_node',
        parameters=[os.path.join(cov_pkg, 'config', 'coverage.yaml'),
                    {'use_sim_time': True}],
        output='screen',
    )])

    rviz_cfg = os.path.join(robot_pkg, 'rviz', 'slam_fusion.rviz')
    rviz = TimerAction(period=12.0, actions=[Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', rviz_cfg] if os.path.exists(rviz_cfg) else [],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )])

    return LaunchDescription([
        gazebo, rsp, spawn, bridge,
        preprocessing, fusion,
        slam, coverage, rviz,
    ])
