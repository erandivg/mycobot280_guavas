#!/usr/bin/env python3
"""Publica la imagen de una webcam USB a 640x480, comprimida en JPEG.

Salidas : /camera/image/compressed  (sensor_msgs/CompressedImage, JPEG, frame camera_optical_frame)
          /camera/image             (sensor_msgs/Image rgb8, solo con publish_raw:=true)
          /camera/camera_info       (sensor_msgs/CameraInfo, solo tamaño: la cámara no está calibrada)

La imagen comprimida pesa ~60 KB contra 900 KB sin comprimir, y por eso llega más fluida.
Se ve con: ros2 run rqt_image_view rqt_image_view /camera/image/compressed

Se pide a la cámara 640x480 en MJPG (menos ancho de banda USB que YUYV). Si la cámara entrega
otro tamaño, el cuadro se reescala a width x height antes de publicarlo.
Con poca luz muchas webcams alargan la exposición y bajan solas a 5-10 fps
(exposure_dynamic_framerate); con fixed_fps:=true se desactiva para mantener los
fps pedidos, a cambio de una imagen más oscura.
Si la cámara no está conectada o se desconecta, el nodo no se cae: avisa y reintenta.

Imagen neutral (por defecto): se apagan la auto-exposición, el balance de blancos automático y
la compensación de contraluz, y brillo/contraste/saturación/gain/etc. vuelven a su valor de
fábrica, para que el brillo no cambie solo entre cuadros. Se hace con v4l2-ctl
(sudo apt install v4l-utils). Parámetros:
  auto_exposure:=true        vuelve a dejar la exposición automática
  exposure:=200              exposición manual (unidades de la cámara, casi siempre 100 µs;
                             a 30 fps no pases de ~330). -1 = valor de fábrica
  auto_white_balance:=true   vuelve a dejar el balance de blancos automático
  wb_temperature:=4600       temperatura de color fija en K. -1 = valor de fábrica
  reset_image_ctrls:=false   no tocar brillo/contraste/saturación/gain
Para ver qué controles tiene tu cámara: v4l2-ctl -d /dev/video0 --list-ctrls

Ejecutar (con el entorno virtual activo, que tiene opencv):
  source /opt/ros/humble/setup.bash
  source install/setup.bash        (desde la raíz del espacio de trabajo)
  source .venv/bin/activate
  ros2 run mycobot_280_real webcam_node.py --ros-args -p device:=0
"""
import re
import subprocess
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image


class Webcam(Node):
    def __init__(self):
        super().__init__('webcam')
        P = self.declare_parameter
        P('device', 0)                     # /dev/videoN
        P('width', 640)
        P('height', 480)
        P('fps', 30.0)
        P('fixed_fps', False)              # True = no dejar que la auto-exposición baje los fps (imagen más oscura)
        P('frame_id', 'camera_optical_frame')
        P('retry_s', 2.0)                  # espera entre intentos de abrir la cámara
        P('jpeg_quality', 80)              # 0-100: más alto = mejor imagen y más pesada
        P('publish_raw', False)            # publicar también /camera/image sin comprimir
        P('auto_exposure', False)          # False = exposición fija (el brillo no cambia solo)
        P('exposure', -1)                  # exposición manual; -1 = valor de fábrica
        P('auto_white_balance', False)     # False = color fijo
        P('wb_temperature', -1)            # K; -1 = valor de fábrica
        P('reset_image_ctrls', True)       # brillo, contraste, saturación, gain... a fábrica

        g = lambda n: self.get_parameter(n).value
        self.device, self.w, self.h = g('device'), g('width'), g('height')
        self.fps, self.fixed_fps, self.frame_id = g('fps'), g('fixed_fps'), g('frame_id')
        self.retry_s = g('retry_s')
        self.jpeg_params = [cv2.IMWRITE_JPEG_QUALITY, g('jpeg_quality')]
        self.publish_raw = g('publish_raw')
        self.auto_exposure, self.exposure = g('auto_exposure'), g('exposure')
        self.auto_wb, self.wb_temp = g('auto_white_balance'), g('wb_temperature')
        self.reset_ctrls = g('reset_image_ctrls')
        self.ctrls_pending = False         # aplicar controles tras el primer cuadro

        # Confiable con profundidad 1: con best effort, DDS pierde fragmentos de las imágenes
        # grandes (640x480x3 = 900 KB) y casi no llegan cuadros completos.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.jpg_pub = self.create_publisher(CompressedImage, '/camera/image/compressed', qos)
        self.img_pub = self.create_publisher(Image, '/camera/image', qos) if self.publish_raw else None
        self.info_pub = self.create_publisher(CameraInfo, '/camera/camera_info', 10)

        # Timer más rápido que la cámara: cap.read() espera al siguiente cuadro, así que el nodo
        # publica al ritmo real de la cámara. (Un hilo propio para leer da segfault al cerrar
        # con rclpy de Humble.)
        self.cap = None
        self.next_try = 0.0
        self.create_timer(0.5 / self.fps, self.tick)

    def open(self):
        cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            return None
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.w)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.h)
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)          # siempre el cuadro más reciente
        if self.fixed_fps:
            # OpenCV no expone este control; si la cámara no lo tiene, no pasa nada
            subprocess.run(['v4l2-ctl', '-d', f'/dev/video{self.device}',
                            '-c', 'exposure_dynamic_framerate=0'], capture_output=True)
        real = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        self.get_logger().info(
            f'Cámara /dev/video{self.device} abierta: entrega {real[0]}x{real[1]}, '
            f'se publica a {self.w}x{self.h}')
        self.ctrls_pending = True
        return cap

    def tick(self):
        now = time.monotonic()
        if self.cap is None:
            if now < self.next_try:
                return
            self.cap = self.open()
            if self.cap is None:
                self.get_logger().warn(
                    f'No se pudo abrir /dev/video{self.device}; reintento en {self.retry_s:.0f} s',
                    throttle_duration_sec=10.0)
                self.next_try = now + self.retry_s
                return

        ok, bgr = self.cap.read()
        if not ok:
            self.get_logger().warn('La cámara dejó de entregar imágenes; se vuelve a abrir')
            self.cap.release()
            self.cap = None
            self.next_try = now + self.retry_s
            return
        if self.ctrls_pending:
            # Después del primer cuadro: varias webcams reinician sus controles al empezar a transmitir
            self.ctrls_pending = False
            self.apply_controls()
        self.publish(bgr)

    # ---------- controles de imagen (v4l2-ctl) ----------
    def list_ctrls(self):
        """{nombre: {'min','max','default','value'}} de los controles de la cámara."""
        try:
            out = subprocess.run(['v4l2-ctl', '-d', f'/dev/video{self.device}', '--list-ctrls'],
                                 capture_output=True, text=True, timeout=3).stdout
        except (FileNotFoundError, subprocess.TimeoutExpired):
            return None
        ctrls = {}
        for line in out.splitlines():
            m = re.match(r'\s*(\w+)\s+0x[0-9a-fA-F]+\s+\((\w+)\)\s*:(.*)', line)
            if m:
                ctrls[m.group(1)] = {k: int(v) for k, v in re.findall(r'(\w+)=(-?\d+)', m.group(3))}
        return ctrls

    def apply_controls(self):
        c = self.list_ctrls()
        if c is None:
            self.get_logger().warn('No está v4l2-ctl (sudo apt install v4l-utils): '
                                   'la cámara queda con sus ajustes automáticos')
            return
        dev = f'/dev/video{self.device}'
        hechos = []

        def setc(name, val):
            """Fija un control si la cámara lo tiene. Devuelve True si existía."""
            if name not in c:
                return False
            r = subprocess.run(['v4l2-ctl', '-d', dev, '-c', f'{name}={val}'],
                               capture_output=True, text=True)
            hechos.append(f'{name}={val}' + ('' if r.returncode == 0 else ' (falló)'))
            return True

        def default(name, pedido):
            return pedido if pedido > 0 else c[name].get('default', c[name].get('value'))

        # Exposición. El nombre cambia según la versión del kernel. Menú: 1 = manual, 3 = automática
        if not self.auto_exposure:
            setc('auto_exposure', 1) or setc('exposure_auto', 1)
            for n in ('exposure_time_absolute', 'exposure_absolute'):
                if n in c:
                    setc(n, default(n, self.exposure))
                    break
            setc('exposure_dynamic_framerate', 0)
        else:
            setc('auto_exposure', 3) or setc('exposure_auto', 3)

        # Balance de blancos
        if not self.auto_wb:
            setc('white_balance_automatic', 0) or setc('white_balance_temperature_auto', 0)
            if 'white_balance_temperature' in c:
                setc('white_balance_temperature', default('white_balance_temperature', self.wb_temp))
        else:
            setc('white_balance_automatic', 1) or setc('white_balance_temperature_auto', 1)

        # Ajustes de imagen a valores de fábrica; la compensación de contraluz aclara sola: apagada
        if self.reset_ctrls:
            for n in ('brightness', 'contrast', 'saturation', 'hue', 'gamma', 'gain', 'sharpness'):
                if n in c and 'default' in c[n]:
                    setc(n, c[n]['default'])
            setc('backlight_compensation', 0)

        self.get_logger().info('Controles de cámara: ' + (', '.join(hechos) or 'ninguno disponible'))

    def publish(self, bgr):
        if bgr.shape[1] != self.w or bgr.shape[0] != self.h:
            bgr = cv2.resize(bgr, (self.w, self.h), interpolation=cv2.INTER_AREA)
        stamp = self.get_clock().now().to_msg()

        ok, jpg = cv2.imencode('.jpg', bgr, self.jpeg_params)
        if ok:
            msg = CompressedImage()
            msg.header.stamp, msg.header.frame_id = stamp, self.frame_id
            msg.format = 'rgb8; jpeg compressed bgr8'     # como compressed_image_transport
            msg.data = jpg.tobytes()
            self.jpg_pub.publish(msg)

        if self.img_pub is not None:
            raw = Image()
            raw.header.stamp, raw.header.frame_id = stamp, self.frame_id
            raw.height, raw.width, raw.encoding = self.h, self.w, 'rgb8'
            raw.step = self.w * 3
            raw.data = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB).tobytes()
            self.img_pub.publish(raw)

        info = CameraInfo()
        info.header.stamp, info.header.frame_id = stamp, self.frame_id
        info.height, info.width = self.h, self.w
        self.info_pub.publish(info)

    def destroy_node(self):
        if self.cap is not None:
            self.cap.release()
        super().destroy_node()


def main():
    rclpy.init()
    node = Webcam()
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
