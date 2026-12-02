"""Lanza el nodo del poli en su namespace.

Uso:
  ros2 launch pillapilla poli.launch.py                      # simulación
  ros2 launch pillapilla poli.launch.py modo:=real           # TurtleBot 2 real
  ros2 launch pillapilla poli.launch.py params_file:=/ruta/mi.yaml

En modo real se cargan poli.yaml y, encima, poli_real.yaml (topics de la Astra y
de /laser1, velocidades y umbrales de visión del laboratorio).

El poli no necesita teclado (no pregunta nada), así que ros2 launch vale sin problema.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodo(context):
    share = get_package_share_directory('pillapilla')
    params = LaunchConfiguration('params_file').perform(context) or os.path.join(
        share, 'config', 'poli.yaml')
    modo = LaunchConfiguration('modo').perform(context)
    ficheros = [params]
    if modo == 'real':
        ficheros.append(os.path.join(share, 'config', 'poli_real.yaml'))
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    if use_sim_time == '':
        use_sim_time = 'false' if modo == 'real' else 'true'

    return [Node(
        package='pillapilla',
        executable='poli',
        # Sin "name": renombraría TODOS los nodos del proceso (también el
        # navegador de Nav2) y habría dos nodos con el mismo nombre.
        namespace=LaunchConfiguration('namespace'),
        parameters=ficheros + [
            {'use_sim_time': use_sim_time.lower() == 'true'}],
        output='screen',
        emulate_tty=True,
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='poli',
                              description='Namespace del robot poli'),
        DeclareLaunchArgument('modo', default_value='sim', choices=['sim', 'real'],
                              description='sim = Gazebo, real = TurtleBot 2'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='YAML de parámetros (vacío = config/poli.yaml)'),
        DeclareLaunchArgument('use_sim_time', default_value='',
                              description='Vacío = true en sim y false en real'),
        OpaqueFunction(function=_nodo),
    ])
