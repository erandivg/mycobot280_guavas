"""Geometría del detector: de (caja 2D + profundidad) a posición 3D y yaw del cubo.

Solo usa numpy, para poder probarlo sin ROS.

Convenciones
  K      = (fx, fy, cx, cy) de camera_info
  T_wc   = matriz 4x4, pose del frame óptico de la cámara en 'world'
  depth  = imagen float32 en metros, profundidad z del frame óptico
           (no distancia euclidiana); inf/nan/0 = sin dato
"""
import numpy as np


def depth_to_meters(data, encoding, height, width, step):
    """sensor_msgs/Image de profundidad -> array float32 en metros."""
    buf = np.frombuffer(data, dtype=np.uint8)
    if encoding == '32FC1':
        return buf.reshape(height, step)[:, :width * 4].copy().view(np.float32).reshape(height, width)
    if encoding == '16UC1':                                   # milímetros (cámaras reales)
        d = buf.reshape(height, step)[:, :width * 2].copy().view(np.uint16).reshape(height, width)
        d = d.astype(np.float32) / 1000.0
        d[d == 0] = np.nan
        return d
    raise ValueError(f'Codificación de profundidad no soportada: {encoding}')


def backproject(u, v, d, K):
    fx, fy, cx, cy = K
    return np.stack([(u - cx) / fx * d, (v - cy) / fy * d, d], axis=-1)


def square_yaw(xy):
    """Yaw de un cuadrado a partir de puntos de su cara (N,2), en [-pi/4, pi/4).

    Un cuadrado lleno tiene segundos momentos isótropos (PCA no sirve), así que se
    usa la componente de 4.o orden: las esquinas (r máximo) están a yaw + 45° + k·90°.
    El peso r^4 hace que dominen las esquinas.
    """
    c = xy - xy.mean(axis=0)
    r2 = (c ** 2).sum(axis=1)
    phi = np.arctan2(c[:, 1], c[:, 0])
    w = r2 ** 2
    a4 = np.arctan2((w * np.sin(4 * phi)).sum(), (w * np.cos(4 * phi)).sum())
    yaw = (a4 - np.pi) / 4.0
    return (yaw + np.pi / 4) % (np.pi / 2) - np.pi / 4


def estimate_cube(depth, box, K, T_wc, cube_h=0.025, band=0.015, z_tol=0.004, min_px=30, pad=0.15):
    """Estima el centro del cubo y su yaw a partir de la cara superior.

    1. Dentro de la caja, la cara superior es lo más cercano a la cámara: se toman los
       píxeles a menos de `band` del percentil 10 de profundidad (candidatos).
    2. Se retroproyectan a 'world' y se conservan los que están a menos de `z_tol`
       de la altura máxima (percentil 95): eso separa la cara superior de las laterales
       aunque la cámara esté algo inclinada.
    3. El centroide de esos puntos es el centro de la cara superior; el centro del cubo
       está cube_h/2 más abajo (cara superior horizontal).

    La caja se agranda `pad` (fracción por lado) antes de buscar la cara superior: si la
    red la entrega desplazada o recortada, la cara completa sigue quedando dentro y el
    centroide no se sesga. La mesa y los otros cubos no estorban: la mesa queda fuera de
    `band` en profundidad, y los otros cubos están a varios cm.

    Devuelve dict(center, top_z, yaw, n) o None si no hay suficiente profundidad válida.
    """
    h, w = depth.shape
    x1, y1, x2, y2 = box
    px, py = pad * (x2 - x1), pad * (y2 - y1)
    x1, y1, x2, y2 = x1 - px, y1 - py, x2 + px, y2 + py
    x1, y1 = max(int(np.floor(x1)), 0), max(int(np.floor(y1)), 0)
    x2, y2 = min(int(np.ceil(x2)), w), min(int(np.ceil(y2)), h)
    if x2 - x1 < 3 or y2 - y1 < 3:
        return None
    roi = depth[y1:y2, x1:x2]
    valid = np.isfinite(roi) & (roi > 0)
    if valid.sum() < min_px:
        return None
    d_ref = np.percentile(roi[valid], 10)
    mask = valid & (roi < d_ref + band)
    vs, us = np.nonzero(mask)
    pc = backproject(us + x1 + 0.5, vs + y1 + 0.5, roi[mask], K)       # (N,3) óptico
    pw = pc @ T_wc[:3, :3].T + T_wc[:3, 3]                             # (N,3) world
    sel = pw[:, 2] > np.percentile(pw[:, 2], 95) - z_tol               # solo cara superior
    pw, pc = pw[sel], pc[sel]
    if len(pw) < min_px:
        return None
    top = pw.mean(axis=0)
    center = top - np.array([0.0, 0.0, cube_h / 2.0])
    return {'center': center, 'top_z': float(top[2]),
            'yaw': float(square_yaw(pw[:, :2])), 'n': int(len(pw)),
            # características para el servo visual, en el frame óptico de la cámara
            'top_cam': pc.mean(axis=0), 'yaw_cam': float(square_yaw(pc[:, :2]))}


def ray_plane(u, v, K, T_wc, plane_z):
    """Respaldo sin profundidad: corta el rayo del píxel con el plano z = plane_z."""
    d = T_wc[:3, :3] @ backproject(np.array(u), np.array(v), np.array(1.0), K)
    o = T_wc[:3, 3]
    if abs(d[2]) < 1e-6:
        return None
    s = (plane_z - o[2]) / d[2]
    return o + s * d if s > 0 else None


def project(p_w, K, T_wc):
    """Punto del mundo -> píxel (u, v), o None si está detrás de la cámara."""
    fx, fy, cx, cy = K
    Rcw = T_wc[:3, :3].T
    pc = Rcw @ (np.asarray(p_w) - T_wc[:3, 3])
    if pc[2] <= 1e-6:
        return None
    return fx * pc[0] / pc[2] + cx, fy * pc[1] / pc[2] + cy
