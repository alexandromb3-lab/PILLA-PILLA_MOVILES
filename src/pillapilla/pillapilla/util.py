"""Utilidades de poses comunes al ladrón y al poli.

Antes estaban en ladron.py; se separan aquí para que ningún robot dependa del
código del otro.
"""

import math

from geometry_msgs.msg import PoseStamped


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
