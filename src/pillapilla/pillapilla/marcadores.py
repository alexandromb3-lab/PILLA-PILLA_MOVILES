"""Dibuja la partida en RViz (solo simulación): escondites, casa y los dos robots.

La posición de los robots es la REAL del simulador, no la de AMCL. Nadie del juego lee
estos marcadores: son solo para ver qué pasa.
"""

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from visualization_msgs.msg import Marker, MarkerArray

from pillapilla.util import crear_pose

COLORES = {'poli': (0.9, 0.0, 0.0, 1.0), 'ladron': (0.0, 0.8, 0.0, 1.0)}


def marcador(ns, num, tipo, pose, diametro, alto, color, texto=''):
    m = Marker()
    m.header.frame_id = 'map'
    m.ns = ns
    m.id = num
    m.type = tipo
    m.pose = pose
    m.scale.x = m.scale.y = diametro
    m.scale.z = alto
    m.color.r, m.color.g, m.color.b, m.color.a = color
    m.text = texto
    return m


class Marcadores(Node):
    def __init__(self):
        super().__init__('marcadores')
        self.declare_parameter('casa', [0.0, 0.0])
        self.declare_parameter('radio_casa', 0.5)
        self.declare_parameter('puntos_busqueda', [0.0, 0.0, 1.0])
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub_fijos = self.create_publisher(MarkerArray, '/pillapilla/escenario', qos)
        self._pub_fijos.publish(self._escenario())
        self._pub_robots = self.create_publisher(MarkerArray, '/pillapilla/robots', 1)
        self._robots = {}
        for nombre in COLORES:
            self.create_subscription(
                Odometry, f'/{nombre}/base_pose_ground_truth',
                lambda msg, nombre=nombre: self._robots.__setitem__(nombre, msg.pose.pose),
                qos_profile_sensor_data)
        self.create_timer(0.1, self._dibujar_robots)

    def _escenario(self):
        marcas = []

        def anadir(x, y, diametro, color, texto, color_texto):
            marcas.append(marcador('escenario', len(marcas), Marker.CYLINDER,
                                   crear_pose(x, y).pose, diametro, 0.02, color))
            pose = crear_pose(x, y - 0.9).pose
            pose.position.z = 0.6
            marcas.append(marcador('escenario', len(marcas), Marker.TEXT_VIEW_FACING, pose,
                                   0.0, 0.6, color_texto, texto))

        puntos = list(self.get_parameter('puntos_busqueda').value)
        for i in range(0, len(puntos), 3):
            x, y, peso = puntos[i:i + 3]
            anadir(x, y, 1.2, (1.0, 0.8 * (1.0 - peso), 0.0, 0.5),
                   f'{i // 3 + 1} ({peso:.1f})', (0.8, 0.0, 0.0, 1.0))
        x, y = self.get_parameter('casa').value
        anadir(x, y, 2.0 * self.get_parameter('radio_casa').value, (0.0, 0.3, 1.0, 0.6),
               'CASA', (0.0, 0.2, 0.8, 1.0))
        return MarkerArray(markers=marcas)

    def _dibujar_robots(self):
        marcas = []
        for nombre, pose in list(self._robots.items()):
            cuerpo = marcador(nombre, 0, Marker.CYLINDER, pose, 0.36, 0.4, COLORES[nombre])
            frente = marcador(nombre, 1, Marker.ARROW, pose, 0.6, 0.12, COLORES[nombre])
            frente.scale.y = 0.12
            marcas += [cuerpo, frente]
        self._pub_robots.publish(MarkerArray(markers=marcas))


def main(args=None):
    rclpy.init(args=args)
    try:
        rclpy.spin(Marcadores())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
