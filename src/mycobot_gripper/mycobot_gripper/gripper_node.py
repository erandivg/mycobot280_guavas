#!/usr/bin/env python3
"""
Nodo ROS 2 para el gripper MG996R controlado por un ESP32 por serial.
El gripper solo abre y cierra; la rotación la da la J6 del cobot.
La rampa del servo la hace el ESP32 (ver firmware/gripper_esp32).

Interfaces:
  Srv  /gripper/open     std_srvs/Trigger  -> abre (open_angle)
  Srv  /gripper/close    std_srvs/Trigger  -> cierra (close_angle)
  Sub  /gripper/command  std_msgs/Bool     -> True = cerrar, False = abrir
  Sub  /gripper/angle    std_msgs/Int32    -> ángulo exacto (se limita entre close y open)
  Pub  /gripper/closed   std_msgs/Bool     -> True cuando terminó de cerrar

Puerto: el ESP32 (normalmente /dev/ttyUSB0). OJO: el myCobot es otro
puerto (/dev/ttyACM*), no los confundas.
"""
import time

import rclpy
import serial
from rclpy.node import Node
from std_msgs.msg import Bool, Int32
from std_srvs.srv import Trigger


class GripperNode(Node):
    def __init__(self):
        super().__init__('mycobot_gripper')

        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('open_angle', 110)
        self.declare_parameter('close_angle', 11)

        p = lambda n: self.get_parameter(n).value
        self.open_angle = int(p('open_angle'))
        self.close_angle = int(p('close_angle'))
        self.current = None
        self.closed = False

        self.get_logger().info(f"Conectando al ESP32 en {p('port')}...")
        self.ser = serial.Serial(p('port'), int(p('baud')), timeout=0)
        time.sleep(2.0)  # el ESP32 se reinicia al abrir el puerto
        self.ser.reset_input_buffer()
        self._send(self.open_angle)

        self.create_service(Trigger, 'gripper/open', self._on_open)
        self.create_service(Trigger, 'gripper/close', self._on_close)
        self.create_subscription(Bool, 'gripper/command', self._on_command, 10)
        self.create_subscription(Int32, 'gripper/angle', self._on_angle, 10)
        self.state_pub = self.create_publisher(Bool, 'gripper/closed', 10)
        self.create_timer(0.05, self._read_serial)
        self._buf = ''

        self.get_logger().info(
            f'Gripper listo. open={self.open_angle}°, close={self.close_angle}°')

    def _send(self, angle):
        self.ser.write(f'A{int(angle)}\n'.encode())

    # ---------- callbacks ----------
    def _on_open(self, req, res):
        self._send(self.open_angle)
        res.success, res.message = True, 'Abriendo'
        return res

    def _on_close(self, req, res):
        self._send(self.close_angle)
        res.success, res.message = True, 'Cerrando'
        return res

    def _on_command(self, msg):
        self._send(self.close_angle if msg.data else self.open_angle)
        self.get_logger().info('Cerrando' if msg.data else 'Abriendo')

    def _on_angle(self, msg):
        lo, hi = sorted((self.open_angle, self.close_angle))
        ang = max(lo, min(hi, int(msg.data)))
        self._send(ang)
        self.get_logger().info(f'Moviendo gripper a {ang}°')

    def _read_serial(self):
        data = self.ser.read(self.ser.in_waiting or 1).decode(errors='ignore')
        self._buf += data
        while '\n' in self._buf:
            line, self._buf = self._buf.split('\n', 1)
            line = line.strip()
            if not line:
                continue
            self.get_logger().debug(f'ESP32: {line}')
            if line.startswith('DONE'):
                self.current = int(line.split()[1])
                self.closed = self.current == self.close_angle
                self.get_logger().info(
                    f"Gripper {'cerrado' if self.closed else 'abierto'} ({self.current}°)")
            elif line == 'READY':
                self.get_logger().info('ESP32 listo')
            elif line == 'ERR':
                self.get_logger().warn('ESP32 no reconoció el comando')
        self.state_pub.publish(Bool(data=self.closed))

    def destroy_node(self):
        try:
            self.ser.close()
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = GripperNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
