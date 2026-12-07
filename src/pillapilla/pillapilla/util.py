"""Utilidades de poses comunes al ladrón y al poli.

Antes estaban en ladron.py; se separan aquí para que ningún robot dependa del
código del otro.
"""

import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState


def crear_pose(x, y, yaw=0.0, frame='map'):
    """PoseStamped en el mapa. El stamp a cero significa 'la última transformada'."""
    pose = PoseStamped()
    pose.header.frame_id = frame
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def yaw_de(orientacion):
    """Ángulo yaw a partir de un cuaternio."""
    q = orientacion
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def poses_con_orientacion(puntos):
    """Convierte puntos (x, y) en poses orientadas hacia el punto siguiente."""
    poses = []
    for i, p in enumerate(puntos):
        if i + 1 < len(puntos):
            sig = puntos[i + 1]
            yaw = math.atan2(sig[1] - p[1], sig[0] - p[0])
        elif i > 0:
            ant = puntos[i - 1]
            yaw = math.atan2(p[1] - ant[1], p[0] - ant[0])
        else:
            yaw = 0.0
        poses.append(crear_pose(p[0], p[1], yaw))
    return poses


def esperar_nav2(nav, nodo, pose_inicial=None):
    """Espera a que AMCL y Nav2 estén activos y haya posición. Sustituye a waitUntilNav2Active.

    La de Nav2 pregunta el estado una vez y espera la respuesta sin límite: si se pierde justo
    al arrancar, el robot se queda colgado para siempre. Aquí se vuelve a preguntar.

    nav: BasicNavigator. nodo: el nodo del juego (con pose_actual()).
    pose_inicial: PoseStamped para AMCL o None si ya está localizado.
    """
    _esperar_activo(nav, 'amcl')
    if pose_inicial is not None:
        nav.setInitialPose(pose_inicial)
    while rclpy.ok() and nodo.pose_actual() is None:
        time.sleep(1.0)
        if pose_inicial is not None and nodo.pose_actual() is None:
            nav.setInitialPose(pose_inicial)
    _esperar_activo(nav, 'bt_navigator')
    nodo.get_logger().info('Nav2 listo')


def _esperar_activo(nav, nombre):
    cliente = nav.create_client(GetState, f'{nombre}/get_state')
    try:
        while rclpy.ok():
            if cliente.wait_for_service(timeout_sec=1.0):
                futuro = cliente.call_async(GetState.Request())
                rclpy.spin_until_future_complete(nav, futuro, timeout_sec=2.0)
                if futuro.done() and futuro.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                    return
                if not futuro.done():
                    cliente.remove_pending_request(futuro)
                time.sleep(0.5)
            else:
                nav.get_logger().info(f'Esperando a {nombre}...', throttle_duration_sec=5.0)
    finally:
        nav.destroy_client(cliente)
