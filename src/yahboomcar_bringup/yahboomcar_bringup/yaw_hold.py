import math


def wrap_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class YawHoldController:
    def __init__(self, enabled=True, cmd_deadband=0.01, min_speed=0.05, kp_per_mps=8.0, angular_limit=0.30):
        self.enabled = bool(enabled)
        self.cmd_deadband = abs(float(cmd_deadband))
        self.min_speed = abs(float(min_speed))
        self.kp_per_mps = float(kp_per_mps)
        self.angular_limit = abs(float(angular_limit))
        self.target_yaw = None

    def reset(self):
        self.target_yaw = None

    def update(self, linear_x, angular_z, current_yaw):
        if not self.enabled or current_yaw is None:
            return angular_z

        linear_x = float(linear_x)
        angular_z = float(angular_z)
        if abs(linear_x) < self.min_speed or abs(angular_z) > self.cmd_deadband:
            self.reset()
            return angular_z

        if self.target_yaw is None:
            self.target_yaw = float(current_yaw)
            return angular_z

        kp = abs(linear_x) * self.kp_per_mps
        correction = kp * wrap_angle(self.target_yaw - float(current_yaw))
        return max(-self.angular_limit, min(self.angular_limit, correction))
