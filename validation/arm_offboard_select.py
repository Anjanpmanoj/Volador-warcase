#!/usr/bin/env python3
"""
arm_offboard_select.py
Standalone arming + OFFBOARD + target selection script.
Run directly inside WSL with: python3 arm_offboard_select.py
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from mavros_msgs.srv import CommandBool, SetMode
from mavros_msgs.msg import State
from messages.msg import SelectedTarget
import time
import sys


class ArmOffboardSelect(Node):
    def __init__(self):
        super().__init__('arm_offboard_select',
                         automatically_declare_parameters_from_overrides=True)
        # Use sim time
        self.set_parameters([rclpy.parameter.Parameter(
            'use_sim_time', rclpy.Parameter.Type.BOOL, True)])

        self.state_ = None
        self.state_sub_ = self.create_subscription(
            State, '/mavros/state',
            lambda msg: setattr(self, 'state_', msg), 10)

        self.arming_client_ = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.set_mode_client_ = self.create_client(SetMode, '/mavros/set_mode')

        self.selected_target_pub_ = self.create_publisher(
            SelectedTarget, '/mission/selected_target', 10)

    def wait_for_state(self, timeout=10.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.state_ is not None:
                return True
        return False

    def arm(self):
        if not self.arming_client_.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('Arming service not available')
            return False
        req = CommandBool.Request()
        req.value = True
        future = self.arming_client_.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result() and future.result().success:
            self.get_logger().info('Drone ARMED successfully')
            return True
        self.get_logger().error(f'Arming failed: {future.result()}')
        return False

    def set_offboard(self):
        if not self.set_mode_client_.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('SetMode service not available')
            return False
        req = SetMode.Request()
        req.custom_mode = 'OFFBOARD'
        future = self.set_mode_client_.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result() and future.result().mode_sent:
            self.get_logger().info('OFFBOARD mode set successfully')
            return True
        self.get_logger().error(f'SetMode failed: {future.result()}')
        return False

    def select_target(self, target_id=1):
        msg = SelectedTarget()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.target_id = target_id
        msg.valid = True
        # Publish multiple times to ensure delivery
        for _ in range(5):
            self.selected_target_pub_.publish(msg)
            time.sleep(0.1)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.get_logger().info(f'Target ID {target_id} selected')


def main():
    rclpy.init()
    node = ArmOffboardSelect()

    print('[1/3] Waiting for MAVROS state...')
    if not node.wait_for_state(timeout=15.0):
        print('ERROR: No MAVROS state received. Is MAVROS running?')
        sys.exit(1)
    print(f'     State: connected={node.state_.connected}, armed={node.state_.armed}, mode={node.state_.mode}')

    time.sleep(1.0)

    print('[2/3] Arming...')
    if not node.arm():
        print('ERROR: Arming failed. PX4 may have pre-arm checks failing.')
        sys.exit(1)

    time.sleep(1.0)

    print('[2b] Setting OFFBOARD mode...')
    node.set_offboard()

    time.sleep(1.0)

    print('[3/3] Selecting Target ID 1...')
    node.select_target(target_id=1)

    print('Done. Drone armed, OFFBOARD mode sent, Target 1 selected.')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
