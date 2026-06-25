import sys
import time

import rclpy
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rclpy.node import Node
from std_srvs.srv import Empty


class AmclGlobalLocalizer(Node):
    def __init__(self):
        super().__init__('amcl_global_localizer')
        self.declare_parameter('amcl_state_service', '/amcl/get_state')
        self.declare_parameter('global_localization_service', '/reinitialize_global_localization')
        self.declare_parameter('wait_timeout_sec', 60.0)
        self.declare_parameter('retry_period_sec', 0.5)
        self.declare_parameter('delay_sec', 1.0)

    def wait_for_amcl_active(self):
        service_name = self.get_parameter('amcl_state_service').value
        timeout = float(self.get_parameter('wait_timeout_sec').value)
        retry_period = float(self.get_parameter('retry_period_sec').value)
        client = self.create_client(GetState, service_name)
        deadline = time.monotonic() + timeout

        self.get_logger().info(f'Waiting for AMCL lifecycle state service: {service_name}')
        while rclpy.ok() and time.monotonic() < deadline:
            if not client.wait_for_service(timeout_sec=retry_period):
                continue
            future = client.call_async(GetState.Request())
            rclpy.spin_until_future_complete(self, future, timeout_sec=retry_period)
            if not future.done() or future.result() is None:
                continue
            state = future.result().current_state
            if state.id == State.PRIMARY_STATE_ACTIVE:
                self.get_logger().info('AMCL is active')
                return True
            self.get_logger().info(f'AMCL state is {state.label}, waiting')

        self.get_logger().error('Timed out waiting for AMCL to become active')
        return False

    def call_global_localization(self):
        service_name = self.get_parameter('global_localization_service').value
        timeout = float(self.get_parameter('wait_timeout_sec').value)
        retry_period = float(self.get_parameter('retry_period_sec').value)
        delay = float(self.get_parameter('delay_sec').value)
        client = self.create_client(Empty, service_name)
        deadline = time.monotonic() + timeout

        if delay > 0.0:
            time.sleep(delay)

        self.get_logger().info(f'Waiting for AMCL global localization service: {service_name}')
        while rclpy.ok() and time.monotonic() < deadline:
            if client.wait_for_service(timeout_sec=retry_period):
                future = client.call_async(Empty.Request())
                rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
                if future.done() and future.result() is not None:
                    self.get_logger().info('Requested AMCL global localization')
                    return True
                self.get_logger().error('Global localization service call failed')
                return False

        self.get_logger().error('Timed out waiting for AMCL global localization service')
        return False


def main(args=None):
    rclpy.init(args=args)
    node = AmclGlobalLocalizer()
    ok = False
    try:
        ok = node.wait_for_amcl_active() and node.call_global_localization()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
