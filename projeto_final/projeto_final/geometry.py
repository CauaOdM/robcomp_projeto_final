"""Operacoes planas compartilhadas pelos controladores e pelo estimador de pose."""

import math


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def compose_planar(x_ab, y_ab, yaw_ab, x_bc, y_bc, yaw_bc):
    """Compoe T_ab * T_bc, retornando a pose de c no frame a."""
    c, s = math.cos(yaw_ab), math.sin(yaw_ab)
    return (x_ab + c * x_bc - s * y_bc,
            y_ab + s * x_bc + c * y_bc,
            normalize_angle(yaw_ab + yaw_bc))
