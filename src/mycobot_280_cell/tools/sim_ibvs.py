"""Simulación cinemática del lazo IBVS (sin ROS ni Gazebo): myCobot 280 + cámara a un costado
del gripper, detección a 10 Hz con latencia y ruido. Uso: python3 tools/sim_ibvs.py"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from ibvs import ConvergenceFilter, features, goal_features, ibvs_step, lift  # noqa: E402
from mycobot_kin import LOWER, UPPER, Arm, rot_z  # noqa: E402

TABLE_Z, CUBE = 0.351, 0.025
T_wb = np.eye(4)
T_wb[2, 3] = TABLE_Z + 0.03                       # world -> g_base (gazebo.launch.py, base_z)
# gripper_tcp -> camera_optical_frame (medida en TF)
T_tc = np.array([[0.0, -1.0, 0.0, -0.032], [1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, -0.026],
                 [0.0, 0.0, 0.0, 1.0]])
HOME = [0.3029, -0.3744, -0.9560, -0.2482, 0.0024, 0.3029]
cubes = {'rojo': (0.17, 0.05, 0.3), 'azul': (0.20, -0.03, -0.2), 'amarillo': (0.14, -0.09, 0.1),
         'lejos': (0.24, 0.10, 0.6), 'cerca': (0.11, 0.0, -0.7)}
G = dict(lam=1.0, vmax=0.04, wmax=0.5, ko=1.5, lam_dls=0.02, qdot_max=0.6, z_floor=TABLE_Z + 0.06)
D_PRE = 0.07
arm = Arm(T_wb)
rng = np.random.default_rng(0)


def run(name, lam=1.0, det_hz=10, lat=0.1, noise_mm=1.0, noise_deg=1.0):
    G['lam'] = lam
    x, y, yaw = cubes[name]
    top = np.array([x, y, TABLE_Z + CUBE])
    R_obj = rot_z(yaw)
    s_star = goal_features(T_tc, D_PRE)
    q = np.array(HOME, float)
    qdot = np.zeros(6)
    dt, t, hist, feat, next_det, t_ok = 0.05, 0.0, [], None, 0.0, None
    cf = ConvergenceFilter()
    while t < 30:
        T_tool = arm.pose(q)
        T_wc = T_tool @ T_tc
        hist.append((t, T_wc))
        if t >= next_det:
            next_det += 1 / det_hz
            Twc_s = min(hist, key=lambda h: abs(h[0] - (t - lat)))[1]     # cámara al tomar la imagen
            s_true = features(top, R_obj, Twc_s)
            pc = np.array([s_true[0] * s_true[2], s_true[1] * s_true[2], s_true[2]])
            pc += rng.normal(0, noise_mm / 1e3, 3)
            feat = lift(pc, s_true[3] + math.radians(rng.normal(0, noise_deg)), Twc_s)
        s = features(feat[0], feat[1], T_wc)
        J, _ = arm.jacobian(q)
        dq, e, _ = ibvs_step(s, s_star, T_wc, T_tool, J, G, q)
        cf.update(e, s[2], dt)
        if cf.ok(0.002, 0.005, math.radians(3)):
            t_ok = t if t_ok is None else t_ok
            if t - t_ok >= 0.5:
                break
        else:
            t_ok = None
        qdot += (dq - qdot) * min(1, dt / 0.08)          # seguimiento del controlador (1er orden)
        q = np.clip(q + qdot * dt, LOWER, UPPER)
        t += dt
    T_tool = arm.pose(q)
    off = np.linalg.norm(T_tool[:2, 3] - [x, y]) * 1e3
    fy = T_tool[:3, 1]                                   # dirección de cierre de los dedos
    dang = ((math.degrees(math.atan2(fy[1], fy[0]) - yaw) + 45) % 90) - 45
    tilt = math.degrees(math.acos(-T_tool[2, 2]))
    print(f"{name:9s} lam={lam}: {'OK ' if t < 30 else 'NO '} en {t:5.2f} s | TCP sobre el cubo a "
          f"{off:4.1f} mm | dedos vs caras {dang:+5.1f}° | inclinación {tilt:.2f}° | TCP a "
          f"{T_tool[2, 3] - top[2]:.3f} m de la cara | q={np.round(q, 2)}")


print(f's* = {np.round(goal_features(T_tc, D_PRE), 3)}')
for n in cubes:
    run(n)
print('-- sin latencia ni ruido')
for n in cubes:
    run(n, lat=0, noise_mm=0, noise_deg=0)
print('-- ganancia alta (lam=2) y detección a 5 Hz')
for n in cubes:
    run(n, lam=2.0, det_hz=5)
