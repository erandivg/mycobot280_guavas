#!/usr/bin/env python3
"""Detecta los cubos con la red PVT + Deformable DETR y estima su pose 3D con la cámara RGB-D.

Entradas : /camera/image, /camera/depth_image (sincronizadas), /camera/camera_info, TF
Salidas  : /cubos/<clase>/pose       (PoseStamped en 'world': centro del cubo + yaw)
           /cubos/<clase>/pose_cam   (PoseStamped en el frame óptico: centro de la CARA SUPERIOR
                                      + giro del cuadrado alrededor del eje óptico; lo usa el
                                      servo visual, con el sello de tiempo de la imagen)
           /cubos/debug_image        (imagen con cajas, centro y orientación)

Estimación 3D (ver cube_geometry.py):
  - Con profundidad: se aísla la cara superior dentro de la caja, se retroproyecta y su
    centroide da la posición; la altura se MIDE, ya no se supone. El yaw sale de la forma
    del cuadrado (válido en [-45°, 45°], simetría de 90°).
  - Sin profundidad válida (opcional, use_plane_fallback): corta el rayo del centro de la
    caja con el plano z = plane_z, como la versión anterior.
  - Cajas que tocan el borde de la imagen se descartan (cubo cortado = centro sesgado).

Ejecutar (con el entorno virtual activo, que tiene torch y transformers):
  source /opt/ros/humble/setup.bash
  source ~/Documents/cobot_ros2/install/setup.bash
  source ~/Documents/cobot_ros2/.venv/bin/activate
  ros2 run mycobot_280_cell cube_detector_node.py --ros-args -p use_sim_time:=true
"""
import math
import os
import sys

import numpy as np
import rclpy
import torch
from geometry_msgs.msg import PoseStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from PIL import Image as PILImage, ImageDraw
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener
from transformers import DeformableDetrForObjectDetection, DeformableDetrImageProcessor

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cube_geometry import depth_to_meters, estimate_cube, project, ray_plane  # noqa: E402

COLORS = {'cubo_rojo': (255, 0, 0), 'cubo_azul': (60, 120, 255), 'cubo_amarillo': (255, 255, 0)}


def quat_to_rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def tf_to_mat(tf):
    T = np.eye(4)
    T[:3, :3] = quat_to_rot(tf.transform.rotation)
    t = tf.transform.translation
    T[:3, 3] = [t.x, t.y, t.z]
    return T


def msg_to_rgb(msg):
    """sensor_msgs/Image (rgb8, bgr8, rgba8, bgra8) -> array RGB (alto, ancho, 3), sin cv_bridge."""
    h, w, step = msg.height, msg.width, msg.step
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding in ('rgb8', 'bgr8'):
        img = buf.reshape(h, step)[:, :w * 3].reshape(h, w, 3)
        return img if msg.encoding == 'rgb8' else img[:, :, ::-1]
    if msg.encoding in ('rgba8', 'bgra8'):
        img = buf.reshape(h, step)[:, :w * 4].reshape(h, w, 4)[:, :, :3]
        return img if msg.encoding == 'rgba8' else img[:, :, ::-1]
    raise ValueError(f'Codificación no soportada: {msg.encoding}')


class CubeDetector(Node):
    def __init__(self):
        super().__init__('cube_detector')
        P = self.declare_parameter
        P('model_path', os.path.expanduser('~/Documents/cobot_ros2/models_ia/ckpt_pvt'))
        P('threshold', 0.5)
        P('cube_size', 0.025)
        P('target_frame', 'world')
        P('rate_hz', 10.0)
        P('image_topic', '/camera/image')
        P('depth_topic', '/camera/depth_image')
        P('info_topic', '/camera/camera_info')
        P('border_px', 3)                  # cajas a menos de esto del borde se descartan
        P('use_plane_fallback', False)     # True = sin profundidad, usar el plano z = plane_z
        P('plane_z', 0.376)               # cara superior de los cubos (mesa 0.351 + 0.025)

        g = lambda n: self.get_parameter(n).value
        self.threshold = g('threshold')
        self.cube_size = g('cube_size')
        self.target = g('target_frame')
        self.period = 1.0 / g('rate_hz')
        self.border = g('border_px')
        self.fallback = g('use_plane_fallback')
        self.plane_z = g('plane_z')

        self.device = 'cuda' if torch.cuda.is_available() else 'cpu'
        path = g('model_path')
        self.get_logger().info(f'Cargando modelo desde {path} en {self.device} ...')
        self.processor = DeformableDetrImageProcessor.from_pretrained(path)
        self.model = DeformableDetrForObjectDetection.from_pretrained(path).eval().to(self.device)
        self.names = self.model.config.id2label
        self.get_logger().info(f'Modelo listo. Clases: {self.names}')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.K = None
        self.last_t = -1e9
        self.pose_pubs = {n: self.create_publisher(PoseStamped, f'/cubos/{n}/pose', 10)
                          for n in self.names.values()}
        self.cam_pubs = {n: self.create_publisher(PoseStamped, f'/cubos/{n}/pose_cam', 10)
                         for n in self.names.values()}
        self.dbg_pub = self.create_publisher(Image, '/cubos/debug_image', 1)

        self.create_subscription(CameraInfo, g('info_topic'), self.on_info, 10)
        rgb_sub = Subscriber(self, Image, g('image_topic'), qos_profile=qos_profile_sensor_data)
        dep_sub = Subscriber(self, Image, g('depth_topic'), qos_profile=qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer([rgb_sub, dep_sub], queue_size=10, slop=0.05)
        self.sync.registerCallback(self.on_images)
        self.add_on_set_parameters_callback(self.on_params)

    def on_params(self, params):
        """Permite ajustar en marcha con `ros2 param set /cube_detector <nombre> <valor>`."""
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name == 'threshold':
                self.threshold = float(p.value)
            elif p.name == 'rate_hz':
                self.period = 1.0 / float(p.value)
            elif p.name == 'border_px':
                self.border = int(p.value)
            elif p.name == 'use_plane_fallback':
                self.fallback = bool(p.value)
            elif p.name == 'plane_z':
                self.plane_z = float(p.value)
            else:
                continue
            self.get_logger().info(f'Parámetro {p.name} = {p.value}')
        return SetParametersResult(successful=True)

    def on_info(self, msg):
        if msg.k[0] > 0:
            self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])   # fx, fy, cx, cy

    def lookup_cam(self, stamp, frame):
        """Pose de la cámara en el instante de la imagen (si no hay, la más reciente)."""
        try:                                             # sin timeout: nunca bloquear el nodo
            return tf_to_mat(self.tf_buffer.lookup_transform(self.target, frame, Time.from_msg(stamp)))
        except Exception:
            return tf_to_mat(self.tf_buffer.lookup_transform(self.target, frame, Time()))

    def on_images(self, rgb_msg, depth_msg):
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self.last_t < self.period:
            return
        self.last_t = now
        if self.K is None:
            self.get_logger().warn('Esperando camera_info', throttle_duration_sec=5.0)
            return

        try:
            rgb = np.ascontiguousarray(msg_to_rgb(rgb_msg))
            depth = depth_to_meters(depth_msg.data, depth_msg.encoding,
                                    depth_msg.height, depth_msg.width, depth_msg.step)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        h, w = rgb.shape[:2]
        if depth.shape != (h, w):
            self.get_logger().error(f'Tamaños distintos: color {rgb.shape[:2]} vs profundidad {depth.shape}',
                                    throttle_duration_sec=5.0)
            return

        frame = rgb_msg.header.frame_id or 'camera_optical_frame'
        try:
            T_wc = self.lookup_cam(rgb_msg.header.stamp, frame)
        except Exception as e:
            self.get_logger().warn(f'Sin TF {self.target} <- {frame}: {e}', throttle_duration_sec=5.0)
            return

        pil = PILImage.fromarray(rgb)
        enc = self.processor(images=pil, return_tensors='pt').to(self.device)
        with torch.no_grad():
            out = self.model(**enc)
        det = self.processor.post_process_object_detection(
            out, threshold=self.threshold, target_sizes=torch.tensor([[h, w]]).to(self.device))[0]

        # La detección más segura de cada clase
        best = {}
        for s, c, b in zip(det['scores'].tolist(), det['labels'].tolist(), det['boxes'].tolist()):
            name = self.names[c]
            if name not in best or s > best[name][0]:
                best[name] = (s, b)

        draw = ImageDraw.Draw(pil)
        for name, (score, box) in best.items():
            x1, y1, x2, y2 = box
            col = COLORS.get(name, (0, 255, 0))
            draw.rectangle([x1, y1, x2, y2], outline=col, width=2)
            draw.text((x1, max(0, y1 - 12)), f'{name} {score:.2f}', fill=col)

            b = self.border
            if x1 < b or y1 < b or x2 > w - b or y2 > h - b:
                draw.text((x1, y2 + 2), 'cortado', fill=col)
                continue

            est = estimate_cube(depth, box, self.K, T_wc, cube_h=self.cube_size)
            if est is not None:
                center, yaw, how = est['center'], est['yaw'], f"prof n={est['n']}"
                self.publish_cam(name, rgb_msg.header, est['top_cam'], est['yaw_cam'])
            elif self.fallback:
                center = ray_plane((x1 + x2) / 2, (y1 + y2) / 2, self.K, T_wc, self.plane_z)
                if center is None:
                    continue
                yaw, how = 0.0, 'plano'
            else:
                self.get_logger().warn(f'{name}: sin profundidad válida en la caja',
                                       throttle_duration_sec=2.0)
                continue

            self.publish(name, rgb_msg.header.stamp, center, yaw)
            self.draw_pose(draw, center, yaw, T_wc, col)
            self.get_logger().info(
                f'{name}: x={center[0]:.3f} y={center[1]:.3f} z={center[2]:.3f} '
                f'yaw={math.degrees(yaw):5.1f}° (conf {score:.2f}, {how})',
                throttle_duration_sec=1.0)

        dbg = Image()
        dbg.header = rgb_msg.header
        dbg.height, dbg.width, dbg.encoding = h, w, 'rgb8'
        dbg.step = w * 3
        dbg.data = np.asarray(pil, dtype=np.uint8).tobytes()
        self.dbg_pub.publish(dbg)

    def publish(self, name, stamp, center, yaw):
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self.target
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, center)
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        self.pose_pubs[name].publish(pose)

    def publish_cam(self, name, header, top_cam, yaw_cam):
        pose = PoseStamped()
        pose.header = header                                  # sello y frame de la imagen
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, top_cam)
        pose.pose.orientation.z = math.sin(yaw_cam / 2)
        pose.pose.orientation.w = math.cos(yaw_cam / 2)
        self.cam_pubs[name].publish(pose)

    def draw_pose(self, draw, center, yaw, T_wc, col):
        top = center + np.array([0.0, 0.0, self.cube_size / 2])
        tip = top + 0.03 * np.array([math.cos(yaw), math.sin(yaw), 0.0])
        a, b = project(top, self.K, T_wc), project(tip, self.K, T_wc)
        if a is None or b is None:
            return
        draw.ellipse([a[0] - 3, a[1] - 3, a[0] + 3, a[1] + 3], fill=col)
        draw.line([a, b], fill=col, width=2)


def main():
    rclpy.init()
    node = CubeDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
