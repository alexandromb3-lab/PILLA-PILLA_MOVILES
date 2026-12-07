"""Lanza el nodo del poli en su namespace.

Uso:
  ros2 launch pillapilla poli.launch.py                      # simulación
  ros2 launch pillapilla poli.launch.py modo:=real           # TurtleBot 2 real
  ros2 launch pillapilla poli.launch.py params_file:=/ruta/mi.yaml

En modo real se cargan poli.yaml y, encima, poli_real.yaml (topics de la Astra y
del LIDAR /scan_filtered, velocidades y umbrales de visión del laboratorio).

Namespace: en simulación el poli vive en /poli (hay dos robots en el mismo simulador).
En el robot real NO hay namespace, porque el Nav2 de la guía del laboratorio
(kobuki-mod navigation-mod.launch.py) no lo usa y el poli tiene que encontrar
/navigate_to_pose y /amcl_pose. Con namespace:=... se fuerza uno concreto.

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
    namespace = LaunchConfiguration('namespace').perform(context)
    if namespace == 'auto':
        namespace = '' if modo == 'real' else 'poli'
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
        namespace=namespace,
        parameters=ficheros + [
            {'use_sim_time': use_sim_time.lower() == 'true'}],
        output='screen',
        emulate_tty=True,
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='auto',
                              description='auto = /poli en sim y sin namespace en real'),
        DeclareLaunchArgument('modo', default_value='sim', choices=['sim', 'real'],
                              description='sim = mvsim, real = TurtleBot 2'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='YAML de parámetros (vacío = config/poli.yaml)'),
        DeclareLaunchArgument('use_sim_time', default_value='',
                              description='Vacío = true en sim y false en real'),
        OpaqueFunction(function=_nodo),
    ])
