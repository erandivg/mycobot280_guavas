#!/usr/bin/env python3
"""
Prueba: abre y cierra el gripper N veces llamando a los servicios
/gripper/open y /gripper/close. Requiere gripper_node corriendo.
"""
import time
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


class GripperTest(Node):
    def __init__(self):
        super().__init__('gripper_test')
        self.declare_parameter('cycles', 3)
        self.declare_parameter('wait_s', 2.0)
        self.open_cli = self.create_client(Trigger, 'gripper/open')
        self.close_cli = self.create_client(Trigger, 'gripper/close')
        for cli in (self.open_cli, self.close_cli):
            while not cli.wait_for_service(timeout_sec=1.0):
                self.get_logger().info('Esperando a gripper_node...')

    def call(self, cli):
        fut = cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut)
        self.get_logger().info(fut.result().message)

    def run(self):
        cycles = int(self.get_parameter('cycles').value)
        wait = float(self.get_parameter('wait_s').value)
        for i in range(cycles):
            self.get_logger().info(f'Ciclo {i + 1}/{cycles}')
            self.call(self.close_cli)
            time.sleep(wait)
            self.call(self.open_cli)
            time.sleep(wait)
        self.get_logger().info('Prueba terminada')


def main():
    rclpy.init()
    node = GripperTest()
    node.run()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
