"""Mapeo en modo multi-máquina: SLAM y RViz en el PC, hardware en el robot.

No lanza la base, el láser ni ninguna TF del robot: todo eso se arranca en el
TurtleBot 2 por ssh, como indica la guía del laboratorio (ver README).

Uso (con el ROS_DOMAIN_ID del robot):
  ros2 launch pillapilla mapeo_pc.launch.py
  ros2 launch pillapilla mapeo_pc.launch.py scan_topic:=/scan rviz:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap


def generate_launch_description():
    slam_share = get_package_share_directory('slam_toolbox')
    slam_params = os.path.join(
        get_package_share_directory('pillapilla'), 'config', 'slam_tb2.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('scan_topic', default_value='/scan_filtered',
                              description='Topic del láser que publica el robot'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false'],
                              description='Abrir RViz en el PC'),
        GroupAction([
            # slam_tb2.yaml y RViz usan /scan: se redirige al topic del robot.
            SetRemap(src='/scan', dst=LaunchConfiguration('scan_topic')),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(slam_share, 'launch', 'online_async_launch.py')),
                launch_arguments={'use_sim_time': 'false',
                                  'slam_params_file': slam_params}.items(),
            ),
            Node(
                package='rviz2', executable='rviz2',
                arguments=['-d', os.path.join(slam_share, 'config',
                                              'slam_toolbox_default.rviz')],
                condition=IfCondition(LaunchConfiguration('rviz')),
            ),
        ]),
    ])
