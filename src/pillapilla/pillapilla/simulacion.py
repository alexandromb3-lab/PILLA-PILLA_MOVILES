"""Piezas comunes de los launch de simulación (sim_poli.launch.py y sim_ladron.launch.py)."""

import math
import os
import subprocess
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from pillapilla.paredes import xml_paredes

ROBOTS = ('poli', 'ladron')     # namespace = nombre del vehículo en el mundo de mvsim
SHARE = get_package_share_directory('pillapilla')
NAV2 = get_package_share_directory('nav2_bringup')
MAPA = os.path.join(SHARE, 'mapas', 'escenario.yaml')


def leer_config(robot):
    with open(os.path.join(SHARE, 'config', f'{robot}.yaml')) as f:
        return yaml.safe_load(f)['/**']['ros__parameters']


def en_marcha(ejecutable):
    """True si ya hay un proceso de ese ejecutable (ruta acabada en `ejecutable`)."""
    return subprocess.run(['pgrep', '-f', f'^([^ ]*python3 )?/[^ ]*/{ejecutable}( |$)'],
                          stdout=subprocess.DEVNULL).returncode == 0


def incluir(ruta, **argumentos):
    """Incluye otro launch sin que sus argumentos se cuelen en el resto."""
    return GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(ruta), launch_arguments=argumentos.items())])


def simulador(gui):
    """mvsim con los dos robots en su salida, y los marcadores para RViz."""
    poli = leer_config('poli')
    acciones = [
        SetEnvironmentVariable('PAREDES_XML', _temporal('paredes_', '.xml', xml_paredes(MAPA)))]
    for robot in ROBOTS:
        x, y, yaw = leer_config(robot)['pose_inicial']
        acciones.append(SetEnvironmentVariable(f'{robot.upper()}_POSE',
                                               f'{x} {y} {math.degrees(yaw)}'))
    return acciones + [
        Node(package='mvsim', executable='mvsim_node', name='mvsim', output='screen',
             parameters=[{
                 'world_file': os.path.join(SHARE, 'mundos', 'escenario.world.xml'),
                 'headless': not gui,
                 'do_fake_localization': False,             # map -> odom lo publica AMCL
                 'force_publish_vehicle_namespace': True,   # /poli/scan, /poli/tf...
             }]),
        Node(package='pillapilla', executable='marcadores', output='screen', parameters=[{
            'casa': [float(v) for v in poli['casa']],
            'radio_casa': float(poli['radio_casa']),
            'puntos_busqueda': [float(v) for v in poli['puntos_busqueda']]}])]


def navegacion(robot):
    """AMCL y Nav2 de un robot, en su namespace."""
    return incluir(os.path.join(NAV2, 'launch', 'bringup_launch.py'),
                   namespace=robot, use_namespace='true', use_sim_time='true', map=MAPA,
                   params_file=_parametros_nav2(robot, leer_config(robot)))


def rviz():
    return incluir(os.path.join(NAV2, 'launch', 'rviz_launch.py'),
                   namespace='poli', use_namespace='true', use_sim_time='true',
                   rviz_config=_config_rviz())


def _mezclar(base, cambios):
    """Aplica `cambios` sobre `base` (diccionarios anidados).

    Si un bloque cambia de plugin se sustituye entero: los parámetros del otro no valen.
    """
    for clave, valor in cambios.items():
        anterior = base.get(clave)
        if (isinstance(valor, dict) and isinstance(anterior, dict)
                and valor.get('plugin', anterior.get('plugin')) == anterior.get('plugin')):
            _mezclar(anterior, valor)
        else:
            base[clave] = valor
    return base


def _temporal(prefijo, sufijo, texto):
    with tempfile.NamedTemporaryFile('w', prefix=prefijo, suffix=sufijo, delete=False) as f:
        f.write(texto)
    return f.name


def _parametros_nav2(robot, config):
    """Parámetros por defecto de Nav2 + nav2_sim.yaml + pose inicial, en un YAML temporal."""
    pose = [float(v) for v in config['pose_inicial']]
    velocidad = float(config[f'velocidad_{robot}'])
    with open(os.path.join(NAV2, 'params', 'nav2_params.yaml')) as f:
        params = yaml.safe_load(f)
    with open(os.path.join(SHARE, 'config', 'nav2_sim.yaml')) as f:
        texto = f.read().replace('<ns>', '/' + robot).replace('<vel>', str(velocidad))
    _mezclar(params, yaml.safe_load(texto))
    _mezclar(params['amcl']['ros__parameters'], {
        'set_initial_pose': True,
        'initial_pose': {'x': pose[0], 'y': pose[1], 'z': 0.0, 'yaw': pose[2]}})
    return _temporal(f'nav2_{robot}_', '.yaml', yaml.safe_dump(params))


def _config_rviz():
    """Vista de Nav2 del poli + escenario, los dos robots, plan del ladrón y cámara."""
    with open(os.path.join(NAV2, 'rviz', 'nav2_namespaced_view.rviz')) as f:
        config = yaml.safe_load(f)
    vista = config['Visualization Manager']

    def display(clase, nombre, topic, durabilidad='Volatile', **extra):
        return {'Class': f'rviz_default_plugins/{clase}', 'Name': nombre, 'Enabled': True,
                'Value': True, 'Topic': {
                    'Value': topic, 'Depth': 1, 'History Policy': 'Keep Last',
                    'Reliability Policy': 'Reliable', 'Durability Policy': durabilidad}, **extra}

    vista['Displays'] += [
        display('MarkerArray', 'Escenario', '/pillapilla/escenario', 'Transient Local'),
        display('MarkerArray', 'Robots', '/pillapilla/robots'),
        display('Path', 'Plan del ladron', '/ladron/plan', Color='0; 160; 0'),
        display('Image', 'Camara del poli', '/poli/pillapilla/deteccion')]
    vista['Views']['Current'].update({'Angle': 0.0, 'Scale': 35.0, 'X': 11.0, 'Y': -6.0})
    return _temporal('pillapilla_', '.rviz', yaml.safe_dump(config))
