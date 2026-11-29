"""Lanza el nodo del ladrón en su namespace SIN preguntar por terminal.

ros2 launch no pasa el teclado al nodo, así que el escondite se indica con el
argumento "escondite". Útil para lanzar muchas partidas seguidas en simulación.
Para jugar escribiendo el número por terminal: ros2 run pillapilla jugar_ladron

Uso:
  ros2 launch pillapilla ladron.launch.py escondite:=3
  ros2 launch pillapilla ladron.launch.py escondite:=2 use_sim_time:=false params_file:=/ruta/mi.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config_por_defecto = os.path.join(
        get_package_share_directory('pillapilla'), 'config', 'ladron.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='ladron',
                              description='Namespace del robot ladrón'),
        DeclareLaunchArgument('params_file', default_value=config_por_defecto,
                              description='Fichero YAML de parámetros del ladrón'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              choices=['true', 'false'],
                              description='true en Gazebo, false en el robot real'),
        DeclareLaunchArgument('escondite',
                              description='Número del escondite (el de la imagen del mapa)'),
        Node(
            package='pillapilla',
            executable='ladron',
            # Sin "name": renombraría TODOS los nodos del proceso (también el
            # navegador de Nav2) y habría dos nodos con el mismo nombre.
            namespace=LaunchConfiguration('namespace'),
            parameters=[
                LaunchConfiguration('params_file'),
                {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                                value_type=bool),
                 'escondite_numero': ParameterValue(LaunchConfiguration('escondite'),
                                                    value_type=int)},
            ],
            output='screen',
            emulate_tty=True,
        ),
    ])
