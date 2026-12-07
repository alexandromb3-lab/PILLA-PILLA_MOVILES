"""Terminal 1 de la simulación: el simulador, RViz y todo lo del POLI (Nav2 y su nodo).

  ros2 launch pillapilla sim_poli.launch.py              # simulador + RViz + poli
  ros2 launch pillapilla sim_poli.launch.py gui:=true    # además, la ventana 3D de mvsim

El ladrón va en otra terminal, como en los robots reales (cada uno desde su PC):
  ros2 launch pillapilla sim_ladron.launch.py escondite:=3

El poli gira hasta que el ladrón avisa de que está escondido. Para otra partida, Ctrl+C en
las dos terminales y volver a lanzar. Las poses de salida y las velocidades se leen de
poli.yaml y ladron.yaml.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from pillapilla import simulacion as sim


def _lanzar(context):
    if sim.en_marcha('mvsim_node'):
        raise RuntimeError('Ya hay una simulación en marcha: ciérrala antes (Ctrl+C en su '
                           'terminal). Dos a la vez se mezclan y los robots se vuelven locos.')

    def activo(nombre):
        return LaunchConfiguration(nombre).perform(context) == 'true'

    acciones = sim.simulador(gui=activo('gui')) + [sim.navegacion('poli')]
    if activo('rviz'):
        acciones.append(sim.rviz())
    acciones.append(sim.incluir(os.path.join(sim.SHARE, 'launch', 'poli.launch.py'), modo='sim'))
    return acciones


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false', choices=['true', 'false'],
                              description='Ventana 3D de mvsim'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false'],
                              description='Abrir RViz'),
        OpaqueFunction(function=_lanzar)])
