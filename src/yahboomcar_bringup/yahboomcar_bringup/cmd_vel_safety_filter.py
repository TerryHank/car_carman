#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class CmdVelSafetyFilter(Node):
    def __init__(self):
        super().__init__("cmd_vel_safety_filter")
        self.declare_parameter("cmd_vel_in", "/cmd_vel")
        self.declare_parameter("cmd_vel_out", "/cmd_vel_safe")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("measured_vel_topic", "/vel_raw")
        self.declare_parameter("scan_x_direction", 1.0)
        self.declare_parameter("scan_y_direction", 1.0)
        self.declare_parameter("min_scan_range", 0.20)
        self.declare_parameter("stop_x_front", 0.42)
        self.declare_parameter("stop_x_rear", 0.20)
        self.declare_parameter("stop_half_width", 0.24)
        self.declare_parameter("stop_half_width_rear", 0.18)
        self.declare_parameter("min_stop_points", 1)
        self.declare_parameter("scan_timeout", 0.6)
        self.declare_parameter("cmd_timeout", 0.5)
        self.declare_parameter("auto_backoff_enabled", True)
        self.declare_parameter("backoff_speed", 0.30)
        self.declare_parameter("backoff_duration", 1.0)
        self.declare_parameter("backoff_cooldown", 0.5)
        self.declare_parameter("stuck_cmd_speed", 0.25)
        self.declare_parameter("stuck_measured_speed", 0.05)
        self.declare_parameter("stuck_duration", 1.0)
        self.declare_parameter("measured_vel_timeout", 0.5)
        self.declare_parameter("repeat_backoff_window", 15.0)
        self.declare_parameter("max_backoffs_in_window", 3)
        self.declare_parameter("blocked_hold_duration", 10.0)

        self.min_scan_range = self.get_parameter("min_scan_range").value
        self.scan_x_direction = 1.0 if self.get_parameter("scan_x_direction").value >= 0.0 else -1.0
        self.scan_y_direction = 1.0 if self.get_parameter("scan_y_direction").value >= 0.0 else -1.0
        self.stop_x_front = self.get_parameter("stop_x_front").value
        self.stop_x_rear = self.get_parameter("stop_x_rear").value
        self.stop_half_width_front = self.get_parameter("stop_half_width").value
        self.stop_half_width_rear = self.get_parameter("stop_half_width_rear").value
        self.min_stop_points = self.get_parameter("min_stop_points").value
        self.scan_timeout = self.get_parameter("scan_timeout").value
        self.cmd_timeout = self.get_parameter("cmd_timeout").value
        self.auto_backoff_enabled = self.get_parameter("auto_backoff_enabled").value
        self.backoff_speed = abs(self.get_parameter("backoff_speed").value)
        self.backoff_duration = self.get_parameter("backoff_duration").value
        self.backoff_cooldown = self.get_parameter("backoff_cooldown").value
        self.stuck_cmd_speed = self.get_parameter("stuck_cmd_speed").value
        self.stuck_measured_speed = self.get_parameter("stuck_measured_speed").value
        self.stuck_duration = self.get_parameter("stuck_duration").value
        self.measured_vel_timeout = self.get_parameter("measured_vel_timeout").value
        self.repeat_backoff_window = self.get_parameter("repeat_backoff_window").value
        self.max_backoffs_in_window = int(self.get_parameter("max_backoffs_in_window").value)
        self.blocked_hold_duration = self.get_parameter("blocked_hold_duration").value

        self.last_scan = None
        self.last_scan_time = None
        self.last_cmd = Twist()
        self.last_cmd_time = None
        self.last_measured_vel = 0.0
        self.last_measured_vel_time = None
        self.stuck_since = None
        self.backoff_until = 0.0
        self.backoff_direction = 0
        self.last_backoff_end = -math.inf
        self.backoff_start_times = []
        self.blocked_hold_until = 0.0

        self.publisher = self.create_publisher(Twist, self.get_parameter("cmd_vel_out").value, 10)
        self.create_subscription(Twist, self.get_parameter("cmd_vel_in").value, self.cmd_callback, 10)
        self.create_subscription(LaserScan, self.get_parameter("scan_topic").value, self.scan_callback, 10)
        self.create_subscription(Twist, self.get_parameter("measured_vel_topic").value, self.measured_vel_callback, 10)
        self.create_timer(0.05, self.publish_safe_cmd)

    def cmd_callback(self, msg):
        self.last_cmd = msg
        self.last_cmd_time = self.get_clock().now()

    def scan_callback(self, msg):
        self.last_scan = msg
        self.last_scan_time = self.get_clock().now()

    def measured_vel_callback(self, msg):
        self.last_measured_vel = msg.linear.x
        self.last_measured_vel_time = self.get_clock().now()

    def now_seconds(self):
        return self.get_clock().now().nanoseconds / 1.0e9

    def age_seconds(self, stamp):
        if stamp is None:
            return math.inf
        return (self.get_clock().now() - stamp).nanoseconds / 1.0e9

    def stop_points(self, front):
        if self.last_scan is None:
            return self.min_stop_points
        count = 0
        for i, distance in enumerate(self.last_scan.ranges):
            if not math.isfinite(distance) or distance < self.min_scan_range:
                continue
            angle = self.last_scan.angle_min + i * self.last_scan.angle_increment
            x = self.scan_x_direction * distance * math.cos(angle)
            y = self.scan_y_direction * distance * math.sin(angle)
            half_width = self.stop_half_width_front if front else self.stop_half_width_rear
            if abs(y) > half_width:
                continue
            if front and 0.0 <= x <= self.stop_x_front:
                count += 1
            elif not front and -self.stop_x_rear <= x <= 0.0:
                count += 1
            if count >= self.min_stop_points:
                return count
        return count

    def command_direction(self, cmd):
        if cmd.linear.x > 1.0e-4:
            return 1
        if cmd.linear.x < -1.0e-4:
            return -1
        return 0

    def direction_blocked(self, direction):
        if direction > 0:
            return self.stop_points(front=True) >= self.min_stop_points
        if direction < 0:
            return self.stop_points(front=False) >= self.min_stop_points
        return False

    def reset_stuck_timer(self):
        self.stuck_since = None

    def purge_backoff_history(self, now):
        self.backoff_start_times = [
            t for t in self.backoff_start_times
            if now - t <= self.repeat_backoff_window
        ]

    def enter_blocked_hold(self, now, reason):
        self.blocked_hold_until = now + self.blocked_hold_duration
        self.backoff_direction = 0
        self.reset_stuck_timer()
        self.get_logger().warn(
            f"{reason}; repeated backoffs did not clear the path, holding stop "
            f"for {self.blocked_hold_duration:.1f}s so Nav2 can abort and choose another goal"
        )

    def in_blocked_hold(self):
        return self.now_seconds() < self.blocked_hold_until

    def stuck_for_cmd(self, direction):
        if direction == 0:
            self.reset_stuck_timer()
            return False
        if abs(self.last_cmd.linear.x) < self.stuck_cmd_speed:
            self.reset_stuck_timer()
            return False
        if self.age_seconds(self.last_measured_vel_time) > self.measured_vel_timeout:
            self.reset_stuck_timer()
            return False
        if abs(self.last_measured_vel) >= self.stuck_measured_speed:
            self.reset_stuck_timer()
            return False

        now = self.now_seconds()
        if self.stuck_since is None:
            self.stuck_since = now
            return False
        return now - self.stuck_since >= self.stuck_duration

    def start_backoff(self, blocked_direction, reason):
        if not self.auto_backoff_enabled or blocked_direction == 0:
            return False
        if blocked_direction < 0:
            self.get_logger().warn(f"{reason}; rear path blocked, holding stop")
            return False
        now = self.now_seconds()
        if now - self.last_backoff_end < self.backoff_cooldown:
            return False

        self.purge_backoff_history(now)
        if (
            self.max_backoffs_in_window > 0
            and len(self.backoff_start_times) >= self.max_backoffs_in_window
        ):
            self.enter_blocked_hold(now, reason)
            return False

        backoff_direction = -blocked_direction
        if self.direction_blocked(backoff_direction):
            self.get_logger().warn(
                f"{reason}; opposite direction is blocked, holding stop"
            )
            return False

        self.backoff_direction = backoff_direction
        self.backoff_until = now + self.backoff_duration
        self.backoff_start_times.append(now)
        self.reset_stuck_timer()
        self.get_logger().warn(
            f"{reason}; backing {'forward' if backoff_direction > 0 else 'rearward'} "
            f"at {self.backoff_speed:.2f} m/s for {self.backoff_duration:.1f}s"
        )
        return True

    def publish_backoff(self):
        safe = Twist()
        safe.linear.x = self.backoff_direction * self.backoff_speed
        safe.angular.z = 0.0
        self.publisher.publish(safe)

    def stop_backoff_if_done(self):
        if self.backoff_direction == 0:
            return False
        now = self.now_seconds()
        if now < self.backoff_until:
            if self.direction_blocked(self.backoff_direction):
                self.get_logger().warn("backoff path blocked; holding stop")
                self.backoff_direction = 0
                self.last_backoff_end = now
                return False
            self.publish_backoff()
            return True
        self.backoff_direction = 0
        self.last_backoff_end = now
        return False

    def publish_safe_cmd(self):
        safe = Twist()
        if self.stop_backoff_if_done():
            return
        if self.in_blocked_hold():
            self.publisher.publish(safe)
            return
        if self.age_seconds(self.last_cmd_time) > self.cmd_timeout:
            self.reset_stuck_timer()
            self.publisher.publish(safe)
            return
        if self.age_seconds(self.last_scan_time) > self.scan_timeout:
            self.reset_stuck_timer()
            self.publisher.publish(safe)
            return

        direction = self.command_direction(self.last_cmd)
        if self.direction_blocked(direction):
            if self.start_backoff(direction, "obstacle inside safety stop window"):
                self.publish_backoff()
                return
            self.publisher.publish(safe)
            return

        if self.stuck_for_cmd(direction):
            if self.start_backoff(direction, "commanded motion but measured speed stayed near zero"):
                self.publish_backoff()
                return
            self.publisher.publish(safe)
            return

        self.publisher.publish(self.last_cmd)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelSafetyFilter()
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
