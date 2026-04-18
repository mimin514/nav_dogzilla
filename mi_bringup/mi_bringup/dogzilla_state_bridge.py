#!/usr/bin/env python3
import math
import traceback

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, TransformStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

from DOGZILLALib import DOGZILLA


def euler_to_quaternion(roll: float, pitch: float, yaw: float):
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return qx, qy, qz, qw


def normalize_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class DogzillaStateBridge(Node):
    def __init__(self):
        super().__init__("dogzilla_state_bridge")

        self.declare_parameter("cmd_topic", "/cmd_vel")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("imu_topic", "/imu/data")
        self.declare_parameter("base_frame_id", "base_link")
        self.declare_parameter("odom_frame_id", "odom")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("rate_hz", 30.0)
        self.declare_parameter("yaw_in_degrees", True)
        self.declare_parameter("roll_pitch_in_degrees", True)
        self.declare_parameter("invert_yaw", False)
        self.declare_parameter("yaw_offset_deg", 0.0)
        self.declare_parameter("cmd_timeout_sec", 0.5)

        self.cmd_topic = self.get_parameter("cmd_topic").value
        self.odom_topic = self.get_parameter("odom_topic").value
        self.imu_topic = self.get_parameter("imu_topic").value
        self.base_frame_id = self.get_parameter("base_frame_id").value
        self.odom_frame_id = self.get_parameter("odom_frame_id").value
        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.rate_hz = float(self.get_parameter("rate_hz").value)
        self.yaw_in_degrees = bool(self.get_parameter("yaw_in_degrees").value)
        self.roll_pitch_in_degrees = bool(self.get_parameter("roll_pitch_in_degrees").value)
        self.invert_yaw = bool(self.get_parameter("invert_yaw").value)
        self.yaw_offset_deg = float(self.get_parameter("yaw_offset_deg").value)
        self.cmd_timeout_sec = float(self.get_parameter("cmd_timeout_sec").value)

        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)
        self.imu_pub = self.create_publisher(Imu, self.imu_topic, 10)
        self.euler_pub = self.create_publisher(Vector3Stamped, "/dogzilla/euler", 10)

        self.cmd_sub = self.create_subscription(
            Twist,
            self.cmd_topic,
            self.cmd_callback,
            10,
        )

        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.cmd_wz = 0.0
        self.last_cmd_time = self.get_clock().now()

        self.x = 0.0
        self.y = 0.0
        self.last_time = self.get_clock().now()

        self.robot = None
        self.connect_robot()

        timer_period = 1.0 / self.rate_hz
        self.timer = self.create_timer(timer_period, self.on_timer)

        self.get_logger().info("dogzilla_state_bridge started")

    def connect_robot(self):
        try:
            self.robot = DOGZILLA()
            self.get_logger().info("Connected to DOGZILLA via DOGZILLALib")
        except Exception as e:
            self.robot = None
            self.get_logger().error(f"Failed to init DOGZILLA: {e}")
            self.get_logger().error(traceback.format_exc())

    def cmd_callback(self, msg: Twist):
        self.cmd_vx = float(msg.linear.x)
        self.cmd_vy = float(msg.linear.y)
        self.cmd_wz = float(msg.angular.z)
        self.last_cmd_time = self.get_clock().now()

    def read_orientation(self):
        if self.robot is None:
            self.connect_robot()
            if self.robot is None:
                return None

        try:
            yaw = float(self.robot.read_yaw())
            roll = float(self.robot.read_roll())
            pitch = float(self.robot.read_pitch())

            if self.yaw_in_degrees:
                yaw = math.radians(yaw + self.yaw_offset_deg)
            else:
                yaw = yaw + math.radians(self.yaw_offset_deg)

            if self.roll_pitch_in_degrees:
                roll = math.radians(roll)
                pitch = math.radians(pitch)

            if self.invert_yaw:
                yaw = -yaw

            yaw = normalize_angle(yaw)
            return roll, pitch, yaw

        except Exception as e:
            self.get_logger().warn(f"Read orientation failed: {e}")
            return None

    def on_timer(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now

        if dt <= 0.0:
            return

        ori = self.read_orientation()
        if ori is None:
            return

        roll, pitch, yaw = ori

        cmd_age = (now - self.last_cmd_time).nanoseconds * 1e-9
        vx = self.cmd_vx
        vy = self.cmd_vy
        wz = self.cmd_wz
        if cmd_age > self.cmd_timeout_sec:
            vx = 0.0
            vy = 0.0
            wz = 0.0

        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)

        world_vx = vx * cos_y - vy * sin_y
        world_vy = vx * sin_y + vy * cos_y

        self.x += world_vx * dt
        self.y += world_vy * dt

        qx, qy, qz, qw = euler_to_quaternion(roll, pitch, yaw)
        stamp = now.to_msg()

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.base_frame_id

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz

        odom.pose.covariance[0] = 0.05
        odom.pose.covariance[7] = 0.05
        odom.pose.covariance[14] = 99999.0
        odom.pose.covariance[21] = 99999.0
        odom.pose.covariance[28] = 99999.0
        odom.pose.covariance[35] = 0.02

        odom.twist.covariance[0] = 0.1
        odom.twist.covariance[7] = 0.1
        odom.twist.covariance[14] = 99999.0
        odom.twist.covariance[21] = 99999.0
        odom.twist.covariance[28] = 99999.0
        odom.twist.covariance[35] = 0.05

        self.odom_pub.publish(odom)

        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self.base_frame_id
        imu.orientation.x = qx
        imu.orientation.y = qy
        imu.orientation.z = qz
        imu.orientation.w = qw
        imu.orientation_covariance[0] = 0.02
        imu.orientation_covariance[4] = 0.02
        imu.orientation_covariance[8] = 0.02
        imu.angular_velocity_covariance[0] = -1.0
        imu.linear_acceleration_covariance[0] = -1.0
        self.imu_pub.publish(imu)

        e = Vector3Stamped()
        e.header.stamp = stamp
        e.header.frame_id = self.base_frame_id
        e.vector.x = roll
        e.vector.y = pitch
        e.vector.z = yaw
        self.euler_pub.publish(e)

        if self.tf_broadcaster is not None:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = self.odom_frame_id
            tf_msg.child_frame_id = self.base_frame_id
            tf_msg.transform.translation.x = self.x
            tf_msg.transform.translation.y = self.y
            tf_msg.transform.translation.z = 0.0
            tf_msg.transform.rotation.x = qx
            tf_msg.transform.rotation.y = qy
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf_msg)


def main(args=None):
    rclpy.init(args=args)
    node = DogzillaStateBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
