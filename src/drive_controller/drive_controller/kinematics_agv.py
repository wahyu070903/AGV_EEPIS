import math
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray, Float64
from tf2_ros import TransformBroadcaster
from sensor_msgs.msg import JointState


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(value, high))


class KinematicsAGV(Node):

    MAX_DT = 1.0
    V_EPS = 1e-3

    def __init__(self):
        super().__init__('kinematics_agv')

        self.declare_parameter('wheelbase', 1.965)
        self.declare_parameter('wheel_radius', 0.235)   # Ok
        self.declare_parameter('max_steering_angle', 0.785398163)
        self.declare_parameter('max_velocity', 2.2)
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('base_frame_id', 'base_footprint')
        self.declare_parameter('publish_tf', True)

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('cmd_wheel_topic', '/ll/cmd_wheel')
        self.declare_parameter('feedback_topic', '/ll/feedback')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('control_rate', 50.0)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('direct', False)
        self.declare_parameter('sim', False)

        self.declare_parameter('left_wheel_joint', 'lr_wheel_joint')
        self.declare_parameter('right_wheel_joint', 'rr_wheel_joint')
        self.declare_parameter('steering_joint', 'steering_joint')
        self.declare_parameter('left_wheel_sign', 1.0)
        self.declare_parameter('right_wheel_sign', 1.0)
        self.declare_parameter('steering_sign', 1.0)


        self.L = self.get_parameter('wheelbase').value
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.delta_max = self.get_parameter('max_steering_angle').value
        self.v_max = self.get_parameter('max_velocity').value
        self.publish_tf = self.get_parameter('publish_tf').value
        self.odom_frame_id = self.get_parameter('odom_frame_id').value
        self.base_frame_id = self.get_parameter('base_frame_id').value

        self.cmd_timeout = self.get_parameter('cmd_timeout').value
        control_rate = self.get_parameter('control_rate').value
        self.direct_mode = self.get_parameter('direct').value
        self.is_sim = self.get_parameter('sim').value

        self.left_wheel_joint = self.get_parameter('left_wheel_joint').value
        self.right_wheel_joint = self.get_parameter('right_wheel_joint').value
        self.steering_joint = self.get_parameter('steering_joint').value

        self.left_wheel_sign = self.get_parameter('left_wheel_sign').value
        self.right_wheel_sign = self.get_parameter('right_wheel_sign').value
        self.steering_sign = self.get_parameter('steering_sign').value
        

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.cmd_v = 0.0       # m/s
        self.cmd_omega = 0.0   # rad/s
        self.last_steering = 0.0
        self.last_cmd_time = None

        self.last_FK_time = None

        if self.is_sim:
            self.feedback_sub = self.create_subscription(
                JointState,
                '/joint_states',
                self.sim_joint_state_callback,
                10
            )
        else:
            self.feedback_sub = self.create_subscription(
                Float32MultiArray,
                self.get_parameter('feedback_topic').value,
                self.forward_kinematics,
                10
            )

        self.cmd_vel_sub = self.create_subscription(
            Twist,
            self.get_parameter('cmd_vel_topic').value,
            self.cmd_vel_callback,
            10
        )

        if self.is_sim:
            self.wheel_pub = self.create_publisher(
                Float64,
                '/robot_model/wheel_cmd_vel',
                10
            )
            self.steer_pub = self.create_publisher(
                Float64,
                '/robot_model/steer_cmd_pos',
                10
            )

        else:
            self.cmd_wheel_pub = self.create_publisher(
                Float32MultiArray,
                self.get_parameter('cmd_wheel_topic').value,
                10
            )

        self.odom_pub = self.create_publisher(
            Odometry,
            self.get_parameter('odom_topic').value,
            10
        )            

        self.control_timer = self.create_timer(
            1.0 / control_rate,
            self.control_loop
        )

        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

    def rpm_to_mps(self, rpm: float) -> float:
        """RPM roda -> kecepatan linear [m/s]."""
        return rpm * 2.0 * math.pi * self.wheel_radius / 60.0

    def mps_to_rpm(self, v: float) -> float:
        """Kecepatan linear [m/s] -> RPM roda."""
        return v * 60.0 / (2.0 * math.pi * self.wheel_radius)

    def sim_joint_state_callback(self, msg: JointState):

        try:
            li = msg.name.index(self.left_wheel_joint)
            ri = msg.name.index(self.right_wheel_joint)
            si = msg.name.index(self.steering_joint)
        except ValueError:
            return

        if (
            len(msg.velocity) <= max(li, ri)
            or len(msg.position) <= si
        ):
            return

        left_rad_s = msg.velocity[li] * self.left_wheel_sign
        right_rad_s = msg.velocity[ri] * self.right_wheel_sign

        wheel_rad_s = (left_rad_s + right_rad_s) / 2.0

        rpm = wheel_rad_s * 60.0 / (2.0 * math.pi)

        steering = msg.position[si] * self.steering_sign

        feedback = Float32MultiArray()
        feedback.data = [float(rpm), float(steering)]

        self.forward_kinematics(feedback, msg.header.stamp)

    def forward_kinematics(self, msg: Float32MultiArray, timestamp=None):
        """
        Input  : msg.data = [wheel speed (RPM), steering angle (rad)]
        Output : kecepatan linear v [m/s], kecepatan angular omega [rad/s],
                lalu integrasi menjadi pose odometry (x [m], y [m], theta [rad])
        """
        if len(msg.data) < 2:
            return

        rpm = msg.data[0]
        delta = clamp(msg.data[1], -self.delta_max, self.delta_max)

        v = self.rpm_to_mps(rpm)
        omega = (v / self.L) * math.tan(delta)

        if timestamp is None:
            now = time.monotonic()
            stamp = self.get_clock().now().to_msg()
        else:
            now = (
                timestamp.sec
                + timestamp.nanosec * 1e-9
            )
            stamp = timestamp

        if self.last_FK_time is None:
            self.last_FK_time = now
            return

        dt = now - self.last_FK_time
        self.last_FK_time = now

        if dt <= 0.0 or dt > self.MAX_DT:
            return

        theta_mid = self.theta + 0.5 * omega * dt

        self.x += v * math.cos(theta_mid) * dt
        self.y += v * math.sin(theta_mid) * dt
        self.theta += omega * dt

        self.theta = (
            (self.theta + math.pi) % (2.0 * math.pi)
        ) - math.pi

        self.publish_odom(stamp, v, omega)

        if self.tf_broadcaster is not None:
            self.publish_transform(stamp)
        
        # NOTE: For steering and drive sign debugging only
        # self.get_logger().info(
        #     f"RPM: {rpm:.2f} | "
        #     f"Steering: {math.degrees(delta):.2f} deg | "
        #     f"Omega: {omega:.3f} rad/s"
        # )


    def publish_odom(self, stamp, v: float, omega: float):
        odom_msg = Odometry()
        odom_msg.header.stamp = stamp
        odom_msg.header.frame_id = self.odom_frame_id
        odom_msg.child_frame_id = self.base_frame_id

        odom_msg.pose.pose.position.x = self.x
        odom_msg.pose.pose.position.y = self.y
        odom_msg.pose.pose.position.z = 0.0
        odom_msg.pose.pose.orientation = yaw_to_quaternion(self.theta)

        # Twist dinyatakan dalam frame base (child_frame_id)
        odom_msg.twist.twist.linear.x = v          # m/s
        odom_msg.twist.twist.angular.z = omega     # rad/s

        self.odom_pub.publish(odom_msg)

    def publish_transform(self, stamp):
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.odom_frame_id
        t.child_frame_id = self.base_frame_id
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation = yaw_to_quaternion(self.theta)
        self.tf_broadcaster.sendTransform(t)


    def cmd_vel_callback(self, msg: Twist):
        self.cmd_v = msg.linear.x        # m/s
        self.cmd_omega = msg.angular.z   # rad/s
        self.last_cmd_time = self.get_clock().now()

    def inverse_kinematics(self, v: float, omega: float):
        """
        Input  : v [m/s], omega [rad/s]
        Output : wheel speed [RPM], steering angle [rad]
        """

        if self.direct_mode:
            wheel_rpm = v
            delta = omega
        else:
            v = clamp(v, -self.v_max, self.v_max)

            if abs(v) < self.V_EPS:
                v = 0.0
                delta = self.last_steering

            else:
                delta = math.atan(self.L * omega / v)
                if abs(delta) > self.delta_max:
                    delta = clamp(delta, -self.delta_max, self.delta_max)

            self.last_steering = delta
            wheel_rpm = self.mps_to_rpm(v)

        return wheel_rpm, delta

    def control_loop(self):
        now = self.get_clock().now()
        stale = (
            self.last_cmd_time is None
            or (now - self.last_cmd_time).nanoseconds * 1e-9 > self.cmd_timeout
        )

        v, omega = (0.0, 0.0) if stale else (self.cmd_v, self.cmd_omega)

        wheel_rpm, steering = self.inverse_kinematics(v, omega)

        if self.is_sim:
            wheel_data = Float64()
            steer_data = Float64()

            # NOTE: [exception] return rad/s not RPM only in simulation because JointController accept rad/s
            #       steer data remain uncahanged 
            wheel_data.data = float(wheel_rpm * 2.0 * math.pi / 60.0)
            steer_data.data = float(steering)

            self.wheel_pub.publish(wheel_data)
            self.steer_pub.publish(steer_data)

        else:
            out = Float32MultiArray()
            out.data = [float(wheel_rpm), float(steering)]   # [RPM, rad]
            self.cmd_wheel_pub.publish(out)            

def main(args=None):
    rclpy.init(args=args)
    node = KinematicsAGV()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()