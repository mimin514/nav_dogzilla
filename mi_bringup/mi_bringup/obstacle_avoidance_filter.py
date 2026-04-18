#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class ObstacleAvoidanceFilter(Node):
    def __init__(self):
        super().__init__("obstacle_avoidance_filter")

        self.declare_parameter("input_cmd_topic", "/cmd_vel")
        self.declare_parameter("output_cmd_topic", "/cmd_vel_safe")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("cmd_timeout_sec", 0.4)
        self.declare_parameter("front_stop_distance", 0.22)
        self.declare_parameter("front_slow_distance", 0.38)
        self.declare_parameter("side_clear_distance", 0.16)
        self.declare_parameter("robot_half_width", 0.22)
        self.declare_parameter("front_angle_deg", 18.0)
        self.declare_parameter("side_angle_deg", 55.0)
        self.declare_parameter("turn_speed", 0.55)
        self.declare_parameter("slow_speed_cap", 0.05)

        self.input_cmd_topic = str(self.get_parameter("input_cmd_topic").value)
        self.output_cmd_topic = str(self.get_parameter("output_cmd_topic").value)
        self.scan_topic = str(self.get_parameter("scan_topic").value)
        self.cmd_timeout_sec = float(self.get_parameter("cmd_timeout_sec").value)
        self.front_stop_distance = float(self.get_parameter("front_stop_distance").value)
        self.front_slow_distance = float(self.get_parameter("front_slow_distance").value)
        self.side_clear_distance = float(self.get_parameter("side_clear_distance").value)
        self.robot_half_width = float(self.get_parameter("robot_half_width").value)
        self.front_angle = math.radians(float(self.get_parameter("front_angle_deg").value))
        self.side_angle = math.radians(float(self.get_parameter("side_angle_deg").value))
        self.turn_speed = float(self.get_parameter("turn_speed").value)
        self.slow_speed_cap = float(self.get_parameter("slow_speed_cap").value)

        self.cmd_pub = self.create_publisher(Twist, self.output_cmd_topic, 10)
        self.cmd_sub = self.create_subscription(Twist, self.input_cmd_topic, self.cmd_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, self.scan_topic, self.scan_callback, 10)

        self.latest_cmd = Twist()
        self.latest_scan = None
        self.last_cmd_time = self.get_clock().now()

        self.timer = self.create_timer(0.05, self.on_timer)
        self.get_logger().info(
            f"obstacle_avoidance_filter started: {self.input_cmd_topic} -> {self.output_cmd_topic}"
        )

    def cmd_callback(self, msg: Twist):
        self.latest_cmd = msg
        self.last_cmd_time = self.get_clock().now()

    def scan_callback(self, msg: LaserScan):
        self.latest_scan = msg

    def sector_stats(self):
        scan = self.latest_scan
        if scan is None:
            return None

        front_min = float("inf")
        left_min = float("inf")
        right_min = float("inf")
        front_hits = 0

        angle = scan.angle_min
        for rng in scan.ranges:
            if not math.isfinite(rng):
                angle += scan.angle_increment
                continue
            if rng < scan.range_min or rng > scan.range_max:
                angle += scan.angle_increment
                continue

            a = normalize_angle(angle)

            if abs(a) <= self.front_angle:
                lateral = abs(rng * math.sin(a))
                if lateral <= self.robot_half_width + 0.08:
                    front_min = min(front_min, rng)
                    front_hits += 1
            elif 0.0 < a <= self.side_angle:
                left_min = min(left_min, rng)
            elif -self.side_angle <= a < 0.0:
                right_min = min(right_min, rng)

            angle += scan.angle_increment

        if front_min == float("inf"):
            front_min = None
        if left_min == float("inf"):
            left_min = None
        if right_min == float("inf"):
            right_min = None

        return front_min, left_min, right_min, front_hits

    def choose_turn_direction(self, left_min, right_min):
        left_free = left_min if left_min is not None else 99.0
        right_free = right_min if right_min is not None else 99.0
        return -1.0 if right_free > left_free else 1.0

    def on_timer(self):
        now = self.get_clock().now()
        cmd_age = (now - self.last_cmd_time).nanoseconds * 1e-9

        safe_cmd = Twist()
        if cmd_age > self.cmd_timeout_sec:
            self.cmd_pub.publish(safe_cmd)
            return

        safe_cmd.linear.x = float(self.latest_cmd.linear.x)
        safe_cmd.linear.y = float(self.latest_cmd.linear.y)
        safe_cmd.angular.z = float(self.latest_cmd.angular.z)

        if safe_cmd.linear.x <= 0.0:
            self.cmd_pub.publish(safe_cmd)
            return

        stats = self.sector_stats()
        if stats is None:
            self.cmd_pub.publish(safe_cmd)
            return

        front_min, left_min, right_min, front_hits = stats
        if front_min is None or front_hits < 2:
            self.cmd_pub.publish(safe_cmd)
            return

        turn_dir = self.choose_turn_direction(left_min, right_min)

        if front_min <= self.front_stop_distance:
            safe_cmd.linear.x = 0.0
            safe_cmd.angular.z = turn_dir * self.turn_speed
        elif front_min <= self.front_slow_distance:
            safe_cmd.linear.x = min(safe_cmd.linear.x, self.slow_speed_cap)
            if abs(safe_cmd.angular.z) < 0.15:
                safe_cmd.angular.z = turn_dir * min(self.turn_speed * 0.6, 0.45)

        # Keep some clearance from side obstacles while moving forward.
        if safe_cmd.linear.x > 0.0:
            if left_min is not None and left_min < self.side_clear_distance:
                safe_cmd.angular.z = min(safe_cmd.angular.z, -0.25)
            if right_min is not None and right_min < self.side_clear_distance:
                safe_cmd.angular.z = max(safe_cmd.angular.z, 0.25)

        self.cmd_pub.publish(safe_cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoidanceFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

