"""Jembatan antara kecepatan roda (dari driver motor) ke /odom + TF odom->base_footprint.

Subscribe:  /wheel_velocities (mrm1_msgs/WheelVelocities) -- left/right m/s
Publish:    /odom (nav_msgs/Odometry)
Broadcast:  TF odom_frame_id -> base_frame_id

Matematika integrasi ada di mrm1_algorithms.differential_drive (pure function,
tidak depend ROS), node ini cuma wrapper I/O-nya.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Quaternion
from tf2_ros import TransformBroadcaster

from mrm1_msgs.msg import WheelVelocities
from mrm1_algorithms.differential_drive import Pose2D, integrate_odometry, wheel_speeds_to_twist


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class OdomBridgeNode(Node):

    def __init__(self):
        super().__init__('odom_bridge_node')

        self.declare_parameter('wheel_separation', 0.4)
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('base_frame_id', 'base_footprint')
        self.declare_parameter('wheel_velocities_topic', '/wheel_velocities')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('publish_tf', True)

        self.wheel_separation = self.get_parameter('wheel_separation').value
        self.odom_frame_id = self.get_parameter('odom_frame_id').value
        self.base_frame_id = self.get_parameter('base_frame_id').value
        self.publish_tf = self.get_parameter('publish_tf').value

        self.pose = Pose2D()
        self.last_stamp = None

        self.odom_pub = self.create_publisher(
            Odometry, self.get_parameter('odom_topic').value, QoSProfile(depth=20))
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(
            WheelVelocities,
            self.get_parameter('wheel_velocities_topic').value,
            self.wheel_velocities_cb,
            QoSProfile(depth=20),
        )

        self.get_logger().info(
            f'odom_bridge_node siap. wheel_separation={self.wheel_separation} m, '
            f'{self.odom_frame_id} -> {self.base_frame_id}'
        )

    def wheel_velocities_cb(self, msg: WheelVelocities):
        stamp = msg.header.stamp
        now_s = stamp.sec + stamp.nanosec * 1e-9

        if self.last_stamp is None:
            self.last_stamp = now_s
            return

        dt = now_s - self.last_stamp
        self.last_stamp = now_s
        if dt <= 0.0:
            return

        linear_x, angular_z = wheel_speeds_to_twist(msg.left, msg.right, self.wheel_separation)
        self.pose = integrate_odometry(self.pose, linear_x, angular_z, dt)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.base_frame_id
        odom.pose.pose.position.x = self.pose.x
        odom.pose.pose.position.y = self.pose.y
        odom.pose.pose.orientation = yaw_to_quaternion(self.pose.theta)
        odom.twist.twist.linear.x = linear_x
        odom.twist.twist.angular.z = angular_z
        self.odom_pub.publish(odom)

        if self.publish_tf:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame_id
            t.child_frame_id = self.base_frame_id
            t.transform.translation.x = self.pose.x
            t.transform.translation.y = self.pose.y
            t.transform.rotation = yaw_to_quaternion(self.pose.theta)
            self.tf_broadcaster.sendTransform(t)


def main():
    rclpy.init()
    node = OdomBridgeNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
