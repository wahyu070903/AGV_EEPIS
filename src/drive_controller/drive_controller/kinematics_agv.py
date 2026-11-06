import math

import rclpy
import time
from rclpy.node import Node
from rclpy.time import Time

from geometry_msgs.msg import Twist, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float32MultiArray
from tf2_ros import TransformBroadcaster, Buffer, TransformListener

def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class KinematicsAGV(Node):
    def __init__(self):
        super().__init__('kinematics_agv')

        '''
            Kinematic Parameters:
            wheelbase (float)             : distance between front and rear axles in meters
            wheel_radius (float)          : radius of the wheels in meters
            max_steering_angle (float)    : maximum steering angle in radians
            max_velocity (float)          : maximum velocity in m/s
            odom_frame_id (str)           : frame ID for the odometry topic
            base_frame_id (str)           : frame ID for the base link
            publish_tf (bool)             : whether to publish TF transforms
            publish_joint_state (bool)    : whether to publish joint states
            steering_joint_name (str)     : name of the steering joint
            wheel_joint_name (str)        : name of the primary wheel joint
            wheel_joint_name_fallback (str): name of the fallback wheel joint
            joint_state_timeout (float)   : timeout for joint state messages in seconds
        '''

        self.declare_parameter('wheelbase', 1.965)
        self.declare_parameter('wheel_radius', 0.235)
        self.declare_parameter('max_steering_angle', 0.785398163)
        self.declare_parameter('max_velocity', 2.2)
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('base_frame_id', 'base_footprint')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('publish_joint_state', False)
        self.declare_parameter('steering_joint_name', 'steering_joint')
        self.declare_parameter('wheel_joint_name', 'l_wheel_joint')
        self.declare_parameter('wheel_joint_name_fallback', 'r_wheel_joint')
        self.declare_parameter('joint_state_timeout', 0.5)

        self.L = self.get_parameter('wheelbase').value
        self.delta_max = self.get_parameter('max_steering_angle').value

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.last_IK_time = time.monotonic()

        self.cmd_sub = self.create_subscription( 
            Float32Multiarray,
            '/low_level/wheel',
            self.IK_update_pose, 
            10
        )

        self.odom_pub = self.create_publisher(
            Odometry,
            '/odom',
            10
        )
    
    def IK_update_pose(self, msg: Float32MultiArray):
        now = time.monotonic()
        dt = now - self.last_IK_time
        
        v = msg.linear.x
        delta = msg.angular.z
        delta = max(-self.delta_max, min(self.delta_max, delta))

        self.x += v * math.cos(self.theta) * dt
        self.y += v * math.sin(self.theta) * dt
        self.theta += (v / self.L) * math.tan(delta) * dt

        self.theta = (self.theta + math.pi) % (2 * math.pi) - math.pi

        self.publish_odom(now)

        self.last_IK_time = now

    def publish_odom(self, stamp):
        odom_msg = Odometry()
        odom_msg.header.stamp = self.stamp.to_msg()
        odom_msg.header.frame_id = self.get_parameter('odom_frame_id').value
        odom_msg.child_frame_id = self.get_parameter('base_frame_id').value

        odom_msg.pose.pose.position.x = self.x
        odom_msg.pose.pose.position.y = self.y
        odom_msg.pose.pose.position.z = 0.0

        q = yaw_to_quaternion(self.theta)
        odom_msg.pose.pose.orientation = q

        # Publish the odometry message
        self.odom_pub.publish(odom_msg)


