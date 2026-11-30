"""Run SLAM, Nav2, exploration, cylinder chase, and arm pickup together.

Start spawn_robot.launch.py first. Set navigation:=false if Nav2 is already running.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    navigation = LaunchConfiguration('navigation')
    visualization = LaunchConfiguration('visualization')
    opencv_preview = LaunchConfiguration('opencv_preview')
    gui_env = {'DISPLAY': os.environ.get('DISPLAY') or ':1'}
    nav_launch = os.path.join(
        get_package_share_directory('erc_ros2_navigation'), 'launch',
        'navigation_with_slam.launch.py')
    explore_launch = os.path.join(
        get_package_share_directory('explore_lite'), 'launch',
        'explore.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('navigation', default_value='true'),
        DeclareLaunchArgument('visualization', default_value='true'),
        DeclareLaunchArgument('opencv_preview', default_value=visualization),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav_launch),
            condition=IfCondition(navigation),
            launch_arguments={'rviz': 'false', 'use_sim_time': 'true'}.items()),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(
                 get_package_share_directory('erc_ros2_navigation'),
                 'rviz', 'mapping_vnc.rviz')],
             parameters=[{'use_sim_time': True}],
             additional_env=gui_env,
             condition=IfCondition(visualization), output='screen'),
        Node(package='erc_gazebo_sensors_py', executable='opencv_preview',
             name='opencv_preview', additional_env=gui_env,
             condition=IfCondition(opencv_preview), output='screen'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(explore_launch),
            launch_arguments={'use_sim_time': 'true'}.items()),
        Node(package='erc_ros2_navigation_py', executable='controller_node',
             name='explore_controller', output='screen',
             parameters=[{'use_sim_time': True}]),
        Node(package='erc_gazebo_sensors_py', executable='chase_the_ball',
             name='cylinder_chase', output='screen',
             parameters=[{'use_sim_time': True}]),
        Node(package='erc_ros2_simple_arm_py', executable='integrated_pickup',
             name='cylinder_pickup', output='screen',
             parameters=[{'use_sim_time': True}]),
    ])
