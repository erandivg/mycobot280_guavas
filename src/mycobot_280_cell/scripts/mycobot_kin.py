"""Cinemática del myCobot 280 + gripper adaptativo para los nodos de control (solo numpy, sin ROS).

Arm modela el brazo en el frame 'world':
    pose(q) = T_wb · fk(q)
fk(q) recorre la misma cadena que urdf/mycobot_280_gripper_camera.urdf.xacro, de g_base
a gripper_tcp (punto entre las yemas; z = dirección de aproximación, y = dirección de
cierre). T_wb (world -> g_base) se lee una vez de TF; calibrate() además comprueba que
el modelo coincida con TF.
"""
import math

import numpy as np

ARM_JOINTS = ['joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
              'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6']
LOWER = np.array([-2.9321, -2.4434, -2.6179, -2.6179, -2.7052, -3.14159])
UPPER = np.array([2.9321, 2.4434, 2.6179, 2.6179, 2.7925, 3.14159])

PI_2 = 1.5708          # el xacro usa este valor, no pi/2 exacto
# Origen (xyz, rpy) de cada articulación revoluta, todas con eje z (del xacro)
JOINT_ORIGINS = [
    ((0.0, 0.0, 0.13156), (0.0, 0.0, 0.0)),
    ((0.0, 0.0, 0.0), (0.0, PI_2, -PI_2)),
    ((-0.1104, 0.0, 0.0), (0.0, 0.0, 0.0)),
    ((-0.096, 0.0, 0.06462), (0.0, 0.0, -PI_2)),
    ((0.0, -0.07318, 0.0), (PI_2, -PI_2, 0.0)),
    ((0.0, 0.0456, 0.0), (-PI_2, 0.0, 0.0)),
]
# joint6_flange -> gripper_base -> gripper_tcp (fijos)
TOOL_ORIGINS = [
    ((0.0, 0.0, 0.034), (1.579, 0.0, 0.0)),
    ((0.0, 0.061, -0.008), (0.0, -PI_2, -PI_2)),
]
BASE_LINK, TOOL_LINK = 'g_base', 'gripper_tcp'


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def origin(xyz, rpy):
    """<origin> de URDF -> 4x4 (R = Rz(yaw) Ry(pitch) Rx(roll))."""
    T = np.eye(4)
    T[:3, :3] = rot_z(rpy[2]) @ rot_y(rpy[1]) @ rot_x(rpy[0])
    T[:3, 3] = xyz
    return T


_J = [origin(*o) for o in JOINT_ORIGINS]
_TOOL = origin(*TOOL_ORIGINS[0]) @ origin(*TOOL_ORIGINS[1])


def fk(q):
    """Pose de gripper_tcp respecto a g_base."""
    T = np.eye(4)
    for Tj, qi in zip(_J, q):
        Rq = np.eye(4)
        Rq[:3, :3] = rot_z(qi)
        T = T @ Tj @ Rq
    return T @ _TOOL


def quat_to_rot(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def vee(S):
    return np.array([S[2, 1] - S[1, 2], S[0, 2] - S[2, 0], S[1, 0] - S[0, 1]]) / 2.0


class Arm:
    def __init__(self, T_wb=None):
        self.T_wb = np.eye(4) if T_wb is None else T_wb

    def calibrate(self, q, T_wb, T_wt):
        """Fija T_wb y compara pose(q) con la pose de gripper_tcp de TF. Devuelve el desfase (m).
        (No corrige nada: el modelo es exacto, un desfase indica xacro o q desincronizados.)"""
        self.T_wb = T_wb
        return float(np.linalg.norm(self.pose(q)[:3, 3] - T_wt[:3, 3]))

    def pose(self, q):
        return self.T_wb @ fk(q)

    def jacobian(self, q, eps=1e-6):
        """Jacobiano geométrico de gripper_tcp en 'world' (diferencias finitas). Devuelve (J, T)."""
        T0 = self.pose(q)
        p0, R0 = T0[:3, 3], T0[:3, :3]
        J = np.zeros((6, 6))
        for i in range(6):
            q1 = np.array(q, dtype=float)
            q1[i] += eps
            T1 = self.pose(q1)
            J[:3, i] = (T1[:3, 3] - p0) / eps
            J[3:, i] = vee(T1[:3, :3] @ R0.T) / eps
        return J, T0


def dls(J, twist, lam=0.05, qdot_max=0.6, q=None, margin=0.15):
    """Mínimos cuadrados amortiguados con saturación uniforme de velocidades articulares.
    Con q, las articulaciones a menos de `margin` rad de su límite no avanzan hacia él."""
    dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), twist)
    if q is not None:
        dq = np.where((q > UPPER - margin) & (dq > 0) | (q < LOWER + margin) & (dq < 0), 0.0, dq)
    m = np.max(np.abs(dq))
    if m > qdot_max:
        dq *= qdot_max / m
    return dq


def orient_error(R, R_des):
    """Error de orientación (Siciliano): ½ Σ r_i × r_d,i, en 'world'."""
    return 0.5 * sum(np.cross(R[:, i], R_des[:, i]) for i in range(3))
