import struct
import can

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray

class CanBusTX(Node):
    def __init__(self, bus):
        super().__init__('can_tx')
        self.bus = bus
        self.linear = 0.0
        self.angular = 0.0
        self.last_cmd_time = self.get_clock().now()

        self.create_subscription(
            Float32MultiArray, '/ll/cmd_wheel', self.cmd_cb, 10)
        self.create_timer(0.02, self.send_cmd_msg)

    def cmd_cb(self, msg):
        if len(msg.data) < 2:
            return
        self.linear = msg.data[0]
        self.angular = msg.data[1]
        self.last_cmd_time = self.get_clock().now()

    def send_cmd_msg(self):
        # Safety: kalau tidak ada perintah > 0.5 s, kirim 0
        age = (self.get_clock().now() - self.last_cmd_time).nanoseconds * 1e-9
        lin, ang = (self.linear, self.angular) if age < 0.5 else (0.0, 0.0)

        msg = can.Message(
            arbitration_id=0x001,
            data=struct.pack('<ff', lin, ang),
            is_extended_id=False,
        )
        try:
            self.bus.send(msg, timeout=0.005)
        except can.CanError as e:
            self.get_logger().error(f'CAN send failed: {e}', throttle_duration_sec=1.0)