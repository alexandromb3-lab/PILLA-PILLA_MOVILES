"""Tests de las utilidades de poses (necesitan geometry_msgs, no un ROS en marcha)."""

import math

from pillapilla.util import crear_pose, poses_con_orientacion, yaw_de


def test_yaw_ida_y_vuelta():
    for yaw in (0.0, 1.0, -2.0, math.pi / 2):
        pose = crear_pose(1.0, 2.0, yaw)
        assert abs(yaw_de(pose.pose.orientation) - yaw) < 1e-9


def test_crear_pose_posicion_y_frame():
    pose = crear_pose(1.5, -2.5)
    assert pose.header.frame_id == 'map'
    assert (pose.pose.position.x, pose.pose.position.y) == (1.5, -2.5)


def test_poses_miran_al_siguiente_punto():
    poses = poses_con_orientacion([(0, 0), (1, 0), (1, 1)])
    yaws = [yaw_de(p.pose.orientation) for p in poses]
    assert abs(yaws[0]) < 1e-9
    assert abs(yaws[1] - math.pi / 2) < 1e-9
    assert abs(yaws[2] - math.pi / 2) < 1e-9     # el último repite el rumbo anterior
