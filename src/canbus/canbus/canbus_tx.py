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
        self.cmd_sub = self.create_subscription(
            Float32MultiArray,
            '/ll/cmd_wheel',
            self.send_cmd_msg,
            10
        )

    def send_cmd_msg(self, msg: Float32MultiArray):
        linear = msg.data[0]
        angular =  msg.data[1]

        data = struct.pack(
            '<ff',
            linear,
            angular
        )

        can_msg = can.Message(
            arbitration_id=0x001,
            data=data,
            is_extended_id=False
        )

        try:
            self.bus.send(can_msg)

            # self.get_logger().info(
            #     f'TX CAN: linear={linear:.2f}, angular={angular:.2f}'
            # )

        except can.CanError as e:
            self.get_logger().error(
                f'CAN send failed: {e}'
            )
