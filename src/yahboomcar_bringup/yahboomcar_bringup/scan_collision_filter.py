#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class ScanCollisionFilter(Node):
    def __init__(self):
        super().__init__("scan_collision_filter")
        self.declare_parameter("input_scan", "/scan")
        self.declare_parameter("output_scan", "/scan_collision")
        self.declare_parameter("min_range", 0.20)
        input_scan = self.get_parameter("input_scan").get_parameter_value().string_value
        output_scan = self.get_parameter("output_scan").get_parameter_value().string_value
        self.min_range = self.get_parameter("min_range").get_parameter_value().double_value
        self.publisher = self.create_publisher(LaserScan, output_scan, 10)
        self.subscription = self.create_subscription(LaserScan, input_scan, self.scan_callback, 10)

    def scan_callback(self, msg):
        filtered = LaserScan()
        filtered.header = msg.header
        filtered.angle_min = msg.angle_min
        filtered.angle_max = msg.angle_max
        filtered.angle_increment = msg.angle_increment
        filtered.time_increment = msg.time_increment
        filtered.scan_time = msg.scan_time
        filtered.range_min = max(msg.range_min, self.min_range)
        filtered.range_max = msg.range_max
        filtered.intensities = msg.intensities
        filtered.ranges = [
            math.inf if math.isfinite(r) and r < self.min_range else r
            for r in msg.ranges
        ]
        self.publisher.publish(filtered)


def main(args=None):
    rclpy.init(args=args)
    node = ScanCollisionFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
