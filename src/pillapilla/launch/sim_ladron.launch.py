"""Terminal 2 de la simulación: todo lo del LADRÓN (Nav2 y su nodo).

Antes hay que tener en otra terminal el simulador con el poli (sim_poli.launch.py).

  ros2 launch pillapilla sim_ladron.launch.py                # escondite al azar
  ros2 launch pillapilla sim_ladron.launch.py escondite:=3   # escondite_3 de ladron.yaml
"""

import os
import random

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from pillapilla import simulacion as sim


def _lanzar(context):
    if not sim.en_marcha('mvsim_node'):
        raise RuntimeError('No hay simulador: lanza antes, en otra terminal, '
                           '"ros2 launch pillapilla sim_poli.launch.py"')
    if sim.en_marcha('pillapilla/ladron'):
        raise RuntimeError('Ya hay un ladrón en marcha: ciérralo antes (Ctrl+C en su terminal)')

    total = sim.leer_config('ladron')['numero_escondites']
    escondite = LaunchConfiguration('escondite').perform(context)
    if escondite == 'azar':
        escondite = str(random.randint(1, total))
    elif escondite not in [str(i) for i in range(1, total + 1)]:
        raise RuntimeError(f'escondite debe ser "azar" o un número de 1 a {total}')
    return [
        LogInfo(msg=f'El ladrón se esconderá en el escondite {escondite}'),
        sim.navegacion('ladron'),
        sim.incluir(os.path.join(sim.SHARE, 'launch', 'ladron.launch.py'), escondite=escondite)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('escondite', default_value='azar',
                              description='Número de escondite (ladron.yaml) o azar'),
        OpaqueFunction(function=_lanzar)])
