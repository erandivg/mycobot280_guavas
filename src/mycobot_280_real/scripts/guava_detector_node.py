#!/usr/bin/env python3
"""Detecta guayabas con la red PVT + Deformable DETR y avisa en la terminal cuántas ve.

Entradas : /camera/image/compressed  (sensor_msgs/CompressedImage, JPEG; con compressed:=false,
                                     /camera/image como sensor_msgs/Image rgb8/bgr8/rgba8/bgra8)
Salidas  : /guayabas/count                     (std_msgs/Int32, número de guayabas en el último cuadro)
           /guayabas/cajas                     (std_msgs/Float32MultiArray, [x1,y1,x2,y2,conf]*N en px)
           /guayabas/debug_image/compressed    (JPEG con las cajas y su confianza)
Ver las detecciones:  ros2 run rqt_image_view rqt_image_view /guayabas/debug_image/compressed
Terminal : "No veo guayabas" o "Veo N guayaba(s)", al cambiar el número y cada log_period_s.

No ver guayabas no es un error: el nodo solo lo avisa y sigue procesando cuadros.

Ejecutar (con el entorno virtual activo, que tiene torch y transformers):
  source /opt/ros/humble/setup.bash
  source install/setup.bash        (desde la raíz del espacio de trabajo)
  source .venv/bin/activate
  ros2 run mycobot_280_real guava_detector_node.py
"""
import io
import os

import numpy as np
import rclpy
import torch
from PIL import Image as PILImage, ImageDraw
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Float32MultiArray, Int32
from transformers import DeformableDetrForObjectDetection, DeformableDetrImageProcessor
from transformers.models.deformable_detr import modeling_deformable_detr


def _msda_forward(self, value, value_spatial_shapes, value_spatial_shapes_list, level_start_index,
                  sampling_locations, attention_weights, im2col_step):
    """Atención deformable multiescala en PyTorch puro, mismo resultado que la de transformers.

    La original apila los valores muestreados de todos los niveles en un tensor enorme antes de
    ponderarlos (cat + sum ~ 65 ms por cuadro en la RTX 4060); aquí se pondera y acumula nivel por
    nivel. Modelo completo: 210 ms -> 86 ms en fp32, idéntico.
    """
    B, _, H, D = value.shape
    _, Q, _, L, P, _ = sampling_locations.shape
    value_list = value.split([h * w for h, w in value_spatial_shapes_list], dim=1)
    grids = (2 * sampling_locations - 1).transpose(1, 2).flatten(0, 1)      # (B*H, Q, L, P, 2)
    weights = attention_weights.transpose(1, 2).reshape(B * H, 1, Q, L, P)
    out = None
    for lvl, (h, w) in enumerate(value_spatial_shapes_list):
        v = value_list[lvl].flatten(2).transpose(1, 2).reshape(B * H, D, h, w)
        s = torch.nn.functional.grid_sample(v, grids[:, :, lvl], mode='bilinear',
                                            padding_mode='zeros', align_corners=False)  # (B*H, D, Q, P)
        o = (s * weights[..., lvl, :]).sum(-1)
        out = o if out is None else out + o
    return out.view(B, H * D, Q).transpose(1, 2).contiguous()


modeling_deformable_detr.MultiScaleDeformableAttention.forward = _msda_forward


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


def espacio_de_trabajo():
    """Raíz del espacio de trabajo: la carpeta que contiene install/ y src/."""
    from ament_index_python.packages import get_package_prefix
    d = get_package_prefix('mycobot_280_real')      # <ws>/install/mycobot_280_real
    while d != os.path.dirname(d):
        if os.path.isdir(os.path.join(d, 'install')) and os.path.isdir(os.path.join(d, 'src')):
            return d
        d = os.path.dirname(d)
    return os.getcwd()


class GuavaDetector(Node):
    def __init__(self):
        super().__init__('guava_detector')
        P = self.declare_parameter
        P('model_path', os.path.join(espacio_de_trabajo(), 'models_ia', 'guayabas', 'ckpt_pvt_v2', 'ckpt_pvt'))
        P('threshold', 0.5)
        P('rate_hz', 30.0)                 # cuadros procesados por segundo (como máximo)
        P('fp16', False)                   # media precisión en GPU: ~70 ms -> ~58 ms por cuadro
        P('log_period_s', 1.0)             # repetir el mensaje aunque el número no cambie
        P('image_topic', '/camera/image')
        P('compressed', True)              # suscribirse a <image_topic>/compressed (JPEG)
        P('jpeg_quality', 80)              # de la imagen de depuración

        g = lambda n: self.get_parameter(n).value
        self.threshold = g('threshold')
        self.period = 1.0 / g('rate_hz')
        self.log_period = g('log_period_s')
        self.jpeg_quality = g('jpeg_quality')

        self.device = 'cuda' if torch.cuda.is_available() else 'cpu'
        # TF32 en las multiplicaciones de matrices (RTX 30/40): ~86 ms -> ~70 ms, diferencia ~1e-3
        torch.backends.cuda.matmul.allow_tf32 = True
        torch.backends.cudnn.allow_tf32 = True
        self.fp16 = bool(g('fp16')) and self.device == 'cuda'
        path = g('model_path')
        self.get_logger().info(f'Cargando modelo desde {path} en {self.device} ...')
        self.processor = DeformableDetrImageProcessor.from_pretrained(path)
        self.model = DeformableDetrForObjectDetection.from_pretrained(path).eval().to(self.device)
        self.get_logger().info(f'Modelo listo. Clases: {self.model.config.id2label}')

        self.last_t = -1e9
        self.last_count = None
        self.last_log = -1e9
        self.count_pub = self.create_publisher(Int32, '/guayabas/count', 10)
        self.cajas_pub = self.create_publisher(Float32MultiArray, '/guayabas/cajas', 10)
        self.dbg_pub = self.create_publisher(CompressedImage, '/guayabas/debug_image/compressed', 1)
        # Confiable con profundidad 1 (ver webcam_node.py): siempre el cuadro más reciente
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        if g('compressed'):
            self.create_subscription(CompressedImage, g('image_topic') + '/compressed',
                                     self.on_image, qos)
        else:
            self.create_subscription(Image, g('image_topic'), self.on_image, qos)
        self.create_timer(5.0, self.check_camera)
        self.add_on_set_parameters_callback(self.on_params)

    def on_params(self, params):
        """Permite ajustar en marcha con `ros2 param set /guava_detector <nombre> <valor>`."""
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name == 'threshold':
                self.threshold = float(p.value)
            elif p.name == 'rate_hz':
                self.period = 1.0 / float(p.value)
            elif p.name == 'log_period_s':
                self.log_period = float(p.value)
            else:
                continue
            self.get_logger().info(f'Parámetro {p.name} = {p.value}')
        return SetParametersResult(successful=True)

    def check_camera(self):
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self.last_t > 5.0:
            self.get_logger().warn('No llegan imágenes de la cámara (¿está corriendo webcam_node?)')

    def on_image(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self.last_t < self.period:
            return
        self.last_t = now

        try:
            if isinstance(msg, CompressedImage):
                pil = PILImage.open(io.BytesIO(msg.data)).convert('RGB')
            else:
                pil = PILImage.fromarray(np.ascontiguousarray(msg_to_rgb(msg)))
        except (ValueError, OSError) as e:
            self.get_logger().error(f'Imagen inválida: {e}', throttle_duration_sec=5.0)
            return
        w, h = pil.size

        enc = self.processor(images=pil, return_tensors='pt').to(self.device)
        with torch.inference_mode(), torch.autocast('cuda', torch.float16, enabled=self.fp16):
            out = self.model(**enc)
        det = self.processor.post_process_object_detection(
            out, threshold=self.threshold, target_sizes=torch.tensor([[h, w]]).to(self.device))[0]
        scores, boxes = det['scores'].tolist(), det['boxes'].tolist()
        n = len(scores)

        self.count_pub.publish(Int32(data=n))
        self.cajas_pub.publish(Float32MultiArray(
            data=[float(v) for s, b in zip(scores, boxes) for v in (*b, s)]))
        if n != self.last_count or now - self.last_log >= self.log_period:
            if n == 0:
                self.get_logger().info('No veo guayabas')
            else:
                confs = ', '.join(f'{s:.2f}' for s in sorted(scores, reverse=True))
                self.get_logger().info(
                    f'Veo {n} guayaba{"s" if n > 1 else ""} (confianza: {confs})')
            self.last_count, self.last_log = n, now

        draw = ImageDraw.Draw(pil)
        for score, (x1, y1, x2, y2) in zip(scores, boxes):
            draw.rectangle([x1, y1, x2, y2], outline=(0, 255, 0), width=2)
            draw.text((x1, max(0, y1 - 12)), f'guayaba {score:.2f}', fill=(0, 255, 0))
        draw.text((5, 5), f'guayabas: {n}', fill=(255, 255, 0))

        buf = io.BytesIO()
        pil.save(buf, format='JPEG', quality=self.jpeg_quality)
        dbg = CompressedImage()
        dbg.header = msg.header
        dbg.format = 'rgb8; jpeg compressed bgr8'     # como compressed_image_transport
        dbg.data = buf.getvalue()
        self.dbg_pub.publish(dbg)


def main():
    rclpy.init()
    node = GuavaDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:                       # Ctrl+C manda un segundo SIGINT mientras se cierra
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
