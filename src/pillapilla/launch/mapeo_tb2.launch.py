"""Hace el mapa del escenario con el TurtleBot 2 real (base Kobuki + LIDAR).

Arranca, en el portátil del robot:
  1. El driver de la base Kobuki (kobuki_node): odometría y TF odom -> base_footprint.
     Escucha la velocidad en "cmd_vel" (el teleop publica ahí).
  2. El driver del LIDAR (RPLidar o Hokuyo), que publica /scan.
  3. Las TF fijas base_footprint -> base_link -> laser (dónde va montado el LIDAR).
  4. slam_toolbox en modo mapeo (publica /map y la TF map -> odom).
  5. RViz con el panel de slam_toolbox (opcional).

El robot se mueve con el teleop, en OTRA terminal:
  ros2 run pillapilla teleop_teclado

Y al terminar, el mapa se guarda con:
  ros2 run pillapilla guardar_mapa escenario

Uso:
  ros2 launch pillapilla mapeo_tb2.launch.py                       # RPLidar en /dev/ttyUSB0
  ros2 launch pillapilla mapeo_tb2.launch.py lidar:=hokuyo         # Hokuyo en /dev/ttyACM0
  ros2 launch pillapilla mapeo_tb2.launch.py lidar:=externo        # el LIDAR ya lo lanzáis aparte
  ros2 launch pillapilla mapeo_tb2.launch.py base:=false           # la base ya la lanzáis aparte
  ros2 launch pillapilla mapeo_tb2.launch.py laser_z:=0.40 laser_yaw:=3.1416 rviz:=true

Los puertos USB cambian según el orden en que se enchufan. Para usar nombres fijos:
  ls -l /dev/serial/by-id/
  ros2 launch pillapilla mapeo_tb2.launch.py puerto_base:=/dev/serial/by-id/usb-... \
      puerto_lidar:=/dev/serial/by-id/usb-...
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PUERTO_LIDAR_POR_DEFECTO = {
    'rplidar': '/dev/ttyUSB0',
    'hokuyo': '/dev/ttyACM0',
}


def nodos_segun_argumentos(context):
    """Crea los nodos que dependen de los argumentos (tipo de LIDAR, base sí/no)."""
    arg = lambda nombre: LaunchConfiguration(nombre).perform(context)  # noqa: E731

    acciones = []

    # 1. Base Kobuki --------------------------------------------------------
    if arg('base') == 'true':
        acciones.append(Node(
            package='kobuki_node',
            executable='kobuki_ros_node',
            name='kobuki_ros_node',
            parameters=[{
                'device_port': arg('puerto_base'),
                'odom_frame': 'odom',
                'base_frame': 'base_footprint',
                'publish_tf': True,
                'use_imu_heading': True,      # el giróscopo da mejor orientación que las ruedas
                'cmd_vel_timeout': 0.6,       # si el teleop se cae, el robot se para
            }],
            # El Kobuki escucha en "commands/velocity"; lo unificamos en "cmd_vel"
            # para que valga cualquier teleop (el nuestro o teleop_twist_keyboard).
            remappings=[('commands/velocity', 'cmd_vel')],
            output='screen',
        ))

    # 2. LIDAR --------------------------------------------------------------
    lidar = arg('lidar')
    puerto_lidar = arg('puerto_lidar') or PUERTO_LIDAR_POR_DEFECTO.get(lidar, '')

    if lidar == 'rplidar':
        acciones.append(Node(
            package='rplidar_ros',
            executable='rplidar_composition',
            name='rplidar',
            parameters=[{
                'serial_port': puerto_lidar,
                'serial_baudrate': int(arg('baudios_lidar')),  # A1/A2: 115200, A2M12/A3: 256000
                'frame_id': 'laser',
                'angle_compensate': True,
            }],
            output='screen',
        ))
    elif lidar == 'hokuyo':
        acciones.append(Node(
            package='urg_node',
            executable='urg_node_driver',
            name='urg_node',
            parameters=[{
                'serial_port': puerto_lidar,
                'laser_frame_id': 'laser',
            }],
            output='screen',
        ))
    elif lidar != 'externo':
        raise RuntimeError(f'lidar:={lidar} no válido. Usa rplidar, hokuyo o externo.')

    return acciones


def generate_launch_description():
    share = get_package_share_directory('pillapilla')
    slam_share = get_package_share_directory('slam_toolbox')

    laser_x = LaunchConfiguration('laser_x')
    laser_z = LaunchConfiguration('laser_z')
    laser_yaw = LaunchConfiguration('laser_yaw')

    return LaunchDescription([
        DeclareLaunchArgument('base', default_value='true', choices=['true', 'false'],
                              description='Lanzar el driver de la base Kobuki'),
        DeclareLaunchArgument('puerto_base', default_value='/dev/kobuki',
                              description='Puerto de la base (/dev/kobuki con la regla udev, '
                                          'si no /dev/ttyUSBx)'),
        DeclareLaunchArgument('lidar', default_value='rplidar',
                              choices=['rplidar', 'hokuyo', 'externo'],
                              description='Modelo de LIDAR montado en el robot'),
        DeclareLaunchArgument('puerto_lidar', default_value='',
                              description='Puerto del LIDAR (vacío = el típico de cada modelo)'),
        DeclareLaunchArgument('baudios_lidar', default_value='115200',
                              description='Solo RPLidar: 115200 (A1, A2M8) o 256000 (A2M12, A3)'),
        DeclareLaunchArgument('laser_x', default_value='0.0',
                              description='Distancia (m) del LIDAR por delante del centro del robot'),
        DeclareLaunchArgument('laser_z', default_value='0.30',
                              description='Altura (m) del LIDAR sobre el suelo'),
        DeclareLaunchArgument('laser_yaw', default_value='0.0',
                              description='Giro (rad) del LIDAR. Si el scan sale al revés, 3.1416'),
        DeclareLaunchArgument('slam_params', default_value=os.path.join(share, 'config',
                                                                        'slam_tb2.yaml'),
                              description='Parámetros de slam_toolbox'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false'],
                              description='Abrir RViz en este ordenador'),

        OpaqueFunction(function=nodos_segun_argumentos),

        # 3. TF fijas del robot (no hay URDF del TurtleBot 2 en Jazzy).
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='tf_base_link',
            arguments=['--x', '0', '--y', '0', '--z', '0.0102',
                       '--frame-id', 'base_footprint', '--child-frame-id', 'base_link'],
        ),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='tf_laser',
            arguments=['--x', laser_x, '--y', '0', '--z', laser_z, '--yaw', laser_yaw,
                       '--frame-id', 'base_footprint', '--child-frame-id', 'laser'],
        ),

        # 4. SLAM
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_share, 'launch', 'online_async_launch.py')),
            launch_arguments={
                'use_sim_time': 'false',
                'slam_params_file': LaunchConfiguration('slam_params'),
            }.items(),
        ),

        # 5. RViz (normalmente mejor en el PC de sobremesa, ver README)
        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-d', os.path.join(slam_share, 'config', 'slam_toolbox_default.rviz')],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
