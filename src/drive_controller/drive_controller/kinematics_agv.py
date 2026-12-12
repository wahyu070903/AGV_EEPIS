import math
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray, Float64
from tf2_ros import TransformBroadcaster
from sensor_msgs.msg import JointState
from builtin_interfaces.msg import Time

def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q

def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(value, high))

def yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))

class KinematicsAGV(Node):

    MAX_DT = 1.0
    V_EPS = 1e-3

    def __init__(self):
        super().__init__('kinematics_agv')

        # [FIX] Harus sama dengan URDF (base_joint x = -1.66) dan dengan robot asli.
        #       1.965 != 1.66 -> radius belok di sim meleset ~18%.
        self.declare_parameter('wheelbase', 1.66)
        self.declare_parameter('wheel_radius', 0.235)   # Ok
        self.declare_parameter('track_width', 0.795)    # Ok
        self.declare_parameter('max_steering_angle', 0.453786)
        self.declare_parameter('max_velocity', 0.5)
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('base_frame_id', 'base_footprint')
        self.declare_parameter('publish_tf', True)

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('cmd_wheel_topic', '/ll/cmd_wheel')
        self.declare_parameter('feedback_topic', '/ll/feedback')
        self.declare_parameter('world_name', 'default')
        self.declare_parameter('model_name', 'AGV_MODEL')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('control_rate', 50.0)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('direct_control', False)
        self.declare_parameter('sim', False)
        
        self.declare_parameter('direct_odom', True)
        self.declare_parameter('zero_start', True)
        # [FIX] low-pass untuk kecepatan hasil diferensiasi pose (direct_odom). 1.0 = tanpa filter
        self.declare_parameter('odom_vel_alpha', 0.3)

        self.declare_parameter('left_wheel_joint', 'lr_wheel_joint')
        self.declare_parameter('right_wheel_joint', 'rr_wheel_joint')
        self.declare_parameter('steering_joint', 'steering_joint')
        self.declare_parameter('left_wheel_sign', 1.0)
        self.declare_parameter('right_wheel_sign', 1.0)
        self.declare_parameter('steering_sign', 1.0)


        self.L = self.get_parameter('wheelbase').value
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.track_width = self.get_parameter('track_width').value
        self.delta_max = self.get_parameter('max_steering_angle').value
        self.v_max = self.get_parameter('max_velocity').value
        self.publish_tf = self.get_parameter('publish_tf').value
        self.odom_frame_id = self.get_parameter('odom_frame_id').value
        self.base_frame_id = self.get_parameter('base_frame_id').value
        self.world_name = self.get_parameter('world_name').value
        self.model_name = self.get_parameter('model_name').value

        self.cmd_timeout = self.get_parameter('cmd_timeout').value
        control_rate = self.get_parameter('control_rate').value
        self.direct_control = self.get_parameter('direct_control').value
        self.direct_odom = self.get_parameter('direct_odom').value
        self.zero_start = self.get_parameter('zero_start').value
        self.is_sim = self.get_parameter('sim').value
        self.vel_alpha = self.get_parameter('odom_vel_alpha').value
        self.filt_v = (0.0, 0.0, 0.0)   # vx, vy, wz terfilter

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
            if self.direct_odom:
                # NOTE: Need to place import here so program not crash when real robot run 
                from gz.transport13 import Node as GzNode
                from gz.msgs10.pose_v_pb2 import Pose_V
                topic = f'/world/{self.world_name}/dynamic_pose/info'
                self.gz = GzNode()
                self.origin = None  
                self.prev = None 
                if not self.gz.subscribe(Pose_V, topic, self.on_poses):
                    raise RuntimeError(f'Failed subscribe to {topic}')
                self.get_logger().info(f"Subscribe {topic}, find model '{self.model_name}'")


            else:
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
            self.r_wheel_pub = self.create_publisher(
                Float64,
                '/robot_model/r_wheel_cmd_vel',
                10
            )
            self.l_wheel_pub = self.create_publisher(
                Float64,
                '/robot_model/l_wheel_cmd_vel',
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

    def on_poses(self, msg):
        for p in msg.pose:
            if p.name == self.model_name:
                self.pose_handle(p, msg.header.stamp)
                return
        names = sorted({p.name for p in msg.pose})
        if names:
            self.get_logger().warn(
                f"Model '{self.model_name}' not found. Available entities: {names}",
                throttle_duration_sec=5.0)
    
    def pose_handle(self, p, stamp):
        if stamp.sec or stamp.nsec:
            ros_stamp = Time(
                sec=int(stamp.sec),
                nanosec=int(stamp.nsec)
            )
            t = stamp.sec + stamp.nsec * 1e-9
        else:
            now = self.get_clock().now()
            ros_stamp = now.to_msg()
            t = now.nanoseconds * 1e-9

        px = p.position.x
        py = p.position.y

        q = p.orientation
        yaw = yaw_from_quat(q.x, q.y, q.z, q.w)

        if self.zero_start:
            if self.origin is None:
                self.origin = (px, py, yaw)

            ox, oy, oyaw = self.origin

            dx = px - ox
            dy = py - oy

            c = math.cos(oyaw)
            s = math.sin(oyaw)

            x = c * dx + s * dy
            y = -s * dx + c * dy

            yaw = wrap(yaw - oyaw)

        else:
            x = px
            y = py

        z = 0.0
        qx = 0.0
        qy = 0.0
        qz = math.sin(yaw / 2.0)
        qw = math.cos(yaw / 2.0)

        vx = vy = wz = 0.0

        if self.prev is not None:
            pt, ppx, ppy, pyaw = self.prev
            dt = t - pt

            if dt <= 0.0:
                return 

            vxw = (x - ppx) / dt
            vyw = (y - ppy) / dt

            c = math.cos(yaw)
            s = math.sin(yaw)

            raw_vx = c * vxw + s * vyw
            raw_vy = -s * vxw + c * vyw
            raw_wz = wrap(yaw - pyaw) / dt

            a = self.vel_alpha
            fvx, fvy, fwz = self.filt_v
            vx = a * raw_vx + (1.0 - a) * fvx
            vy = a * raw_vy + (1.0 - a) * fvy
            wz = a * raw_wz + (1.0 - a) * fwz
            self.filt_v = (vx, vy, wz)

        self.prev = (t, x, y, yaw)

        odom = Odometry()
        odom.header.stamp = ros_stamp
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.base_frame_id

        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = z

        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz

        self.odom_pub.publish(odom)

        if self.tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header = odom.header
            tf.child_frame_id = self.base_frame_id

            tf.transform.translation.x = x
            tf.transform.translation.y = y
            tf.transform.translation.z = z

            tf.transform.rotation = odom.pose.pose.orientation

            self.tf_broadcaster.sendTransform(tf)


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
        delta_joint = clamp(msg.data[1], -self.delta_max, self.delta_max)

        delta = -delta_joint

        v_wheel = self.rpm_to_mps(rpm)
        v = v_wheel * math.cos(delta)
        omega = v_wheel * math.sin(delta) / self.L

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

        if self.direct_control:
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
            wheel_rpm = self.mps_to_rpm(v / math.cos(delta))

        return wheel_rpm, -delta

    def control_loop(self):
        now = self.get_clock().now()
        stale = (
            self.last_cmd_time is None
            or (now - self.last_cmd_time).nanoseconds * 1e-9 > self.cmd_timeout
        )

        v, omega = (0.0, 0.0) if stale else (self.cmd_v, self.cmd_omega)

        wheel_rpm, steering = self.inverse_kinematics(v, omega)

        if self.is_sim:
            r_wheel_data = Float64()
            l_wheel_data = Float64()
            steer_data = Float64()

            # NOTE: [exception] return rad/s not RPM only in simulation because JointController accept rad/s
            #       steer data remain uncahanged
            #       simulation differental gearbox in simulation

            v_center_ms = wheel_rpm * 2.0 * math.pi * self.wheel_radius / 60.0

            if math.isclose(steering, 0.0, abs_tol=1e-6):
                r_speed_ms = v_center_ms
                l_speed_ms = v_center_ms
            else:
                center_radius = self.L / math.sin(steering)
                yaw_rate = v_center_ms / center_radius

                r_speed_ms = yaw_rate * (center_radius - self.track_width / 2.0)
                l_speed_ms = yaw_rate * (center_radius + self.track_width / 2.0)

            r_speed_rad_sec = r_speed_ms / self.wheel_radius
            l_speed_rad_sec = l_speed_ms / self.wheel_radius

            r_wheel_data.data = float(r_speed_rad_sec)
            l_wheel_data.data = float(l_speed_rad_sec)
            steer_data.data = float(steering)

            self.r_wheel_pub.publish(r_wheel_data)
            self.l_wheel_pub.publish(l_wheel_data)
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