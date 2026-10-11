#!/usr/bin/env python3

import sys
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from messages.msg import TargetState, TargetHistory, TrackedTarget, VelocityCommand
from messages.action import FollowTarget
from geometry_msgs.msg import TransformStamped
import tf2_ros

class FollowControllerVerifier(Node):
    def __init__(self):
        super().__init__('follow_controller_verifier')
        
        # TF Broadcaster
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        
        # Publisher for target history and target state
        self.target_pub = self.create_publisher(TargetHistory, '/targets/history', 10)
        self.target_state_pub = self.create_publisher(TargetState, '/targets/target_state', 10)
        
        # Subscriber for follow commands
        self.command_sub = self.create_subscription(
            VelocityCommand,
            '/control/follow_command',
            self.command_callback,
            10
        )
        
        # Action Client for FollowTarget
        self.action_client = ActionClient(self, FollowTarget, 'follow_target')
        
        self.received_commands = []
        self.get_logger().info("Follow Controller Verifier Node started.")

    def command_callback(self, msg):
        self.received_commands.append(msg)
        self.get_logger().info(
            f"Received Follow Command: vx={msg.linear_x:.3f}, vy={msg.linear_y:.3f}, vz={msg.linear_z:.3f}, yaw_rate={msg.angular_yaw:.3f}"
        )

    def publish_tf(self, drone_pos, drone_yaw):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'world'
        t.child_frame_id = 'base_link'
        
        t.transform.translation.x = drone_pos[0]
        t.transform.translation.y = drone_pos[1]
        t.transform.translation.z = drone_pos[2]
        
        # Yaw to quaternion
        half_yaw = drone_yaw * 0.5
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = math.sin(half_yaw)
        t.transform.rotation.w = math.cos(half_yaw)
        
        self.tf_broadcaster.sendTransform(t)

    def publish_target(self, target_id, target_pos, target_vel, consecutive_misses=0, bbox=(0.5, 0.5)):
        hist = TargetHistory()
        hist.header.stamp = self.get_clock().now().to_msg()
        hist.target_id = target_id
        hist.terminated = False
        
        tt = TrackedTarget()
        tt.header.stamp = hist.header.stamp
        tt.target_id = target_id
        tt.position.x = target_pos[0]
        tt.position.y = target_pos[1]
        tt.position.z = target_pos[2]
        tt.velocity.x = target_vel[0]
        tt.velocity.y = target_vel[1]
        tt.velocity.z = target_vel[2]
        tt.bbox_center_x = bbox[0]
        tt.bbox_center_y = bbox[1]
        tt.consecutive_misses = consecutive_misses
        
        hist.history.append(tt)
        self.target_pub.publish(hist)

        # Also publish flat TargetState to /targets/target_state
        state_msg = TargetState()
        state_msg.header.stamp = hist.header.stamp
        state_msg.header.frame_id = 'world'
        state_msg.interface_version = 1
        state_msg.target_id = target_id
        state_msg.position.x = target_pos[0]
        state_msg.position.y = target_pos[1]
        state_msg.position.z = target_pos[2]
        state_msg.velocity.x = target_vel[0]
        state_msg.velocity.y = target_vel[1]
        state_msg.velocity.z = target_vel[2]
        state_msg.bbox_center_x = bbox[0]
        state_msg.bbox_center_y = bbox[1]
        state_msg.bbox_width = 0.1
        state_msg.bbox_height = 0.1
        if consecutive_misses > 10:
            state_msg.track_state = 3
            state_msg.track_state_name = "LOST"
        elif consecutive_misses > 0:
            state_msg.track_state = 2
            state_msg.track_state_name = "COASTING"
        else:
            state_msg.track_state = 1
            state_msg.track_state_name = "CONFIRMED"

        self.target_state_pub.publish(state_msg)

    def flush_commands(self):
        """Consume and discard all pending messages in the subscription queue."""
        time.sleep(0.2)
        rclpy.spin_once(self, timeout_sec=0.1)
        self.received_commands.clear()

def main():
    rclpy.init()
    verifier = FollowControllerVerifier()
    
    # 1. Wait for action server
    print("Waiting for follow_target action server...")
    if not verifier.action_client.wait_for_server(timeout_sec=5.0):
        print("Error: follow_target action server not available. Make sure follow_controller_node is running!")
        sys.exit(1)
        
    print("Action server found. Sending follow goal for Target 1...")
    goal_msg = FollowTarget.Goal()
    goal_msg.target_id = 1
    goal_msg.desired_distance = 15.0
    
    send_goal_future = verifier.action_client.send_goal_async(goal_msg)
    
    # Spin until goal accepted
    while not send_goal_future.done():
        rclpy.spin_once(verifier, timeout_sec=0.1)
    
    goal_handle = send_goal_future.result()
    if not goal_handle.accepted:
        print("Error: Goal was rejected by the follow controller!")
        sys.exit(1)
        
    print("Goal accepted! Running Test 1 (Straight following)...")
    
    drone_pos = [0.0, 0.0, 10.0]
    drone_yaw = 0.0
    target_pos = [20.0, 0.0, 0.0]
    target_vel = [2.0, 0.0, 0.0]
    
    verifier.flush_commands()
    
    # Run for 3 seconds (30 steps at 10Hz) to allow PID to stabilize
    steps = 30
    for i in range(steps):
        verifier.publish_tf(drone_pos, drone_yaw)
        verifier.publish_target(1, target_pos, target_vel)
        rclpy.spin_once(verifier, timeout_sec=0.1)
        time.sleep(0.1)
        
    if not verifier.received_commands:
        print("Error: No velocity commands received on /control/follow_command during Test 1!")
        sys.exit(1)
        
    # Get the last received command
    last_cmd = verifier.received_commands[-1]
    
    print("\n=== Test 1 Verification Results ===")
    print(f"Target position: {target_pos}")
    print(f"Target velocity: {target_vel}")
    print(f"Drone position: {drone_pos}")
    print(f"Drone yaw: {drone_yaw:.3f}")
    print(f"Commanded vx: {last_cmd.linear_x:.3f} (expected > 0 to translate forward)")
    print(f"Commanded vy: {last_cmd.linear_y:.3f} (expected around 0)")
    print(f"Commanded vz: {last_cmd.linear_z:.3f} (expected < 0 to descend)")
    print(f"Commanded yaw_rate: {last_cmd.angular_yaw:.3f} (expected around 0)")
    
    success = True
    if last_cmd.linear_x <= 0.0:
        print("[FAIL] Commanded vx is not positive")
        success = False
    else:
        print("[OK] Commanded vx is positive.")
        
    if last_cmd.linear_z >= 0.0:
        print("[FAIL] Commanded vz is not negative")
        success = False
    else:
        print("[OK] Commanded vz is negative.")
        
    # Test 2: Target moves diagonally, drone is offset
    # Target is at (20, 20, 0), moving with velocity (0, 2.0, 0) -> +Y direction.
    # Desired offset: behind target, which is opposite to velocity direction (-Y).
    # So offset position: (20, 20 - 15, 8.66) = (20, 5, 8.66)
    # Drone is at (10, 0, 8.66), yaw = 0.
    # Drone must translate diagonally toward (20, 5) and yaw to face target (direction to (20,20) is heading = atan2(20-0, 20-10) = 63.4 degrees).
    print("\nRunning Test 2 (Diagonal target motion)...")
    drone_pos = [10.0, 0.0, 8.66]
    drone_yaw = 0.0
    target_pos = [20.0, 20.0, 0.0]
    target_vel = [0.0, 2.0, 0.0]
    
    verifier.flush_commands()
    
    # Run for 3 seconds
    for i in range(30):
        verifier.publish_tf(drone_pos, drone_yaw)
        verifier.publish_target(1, target_pos, target_vel)
        rclpy.spin_once(verifier, timeout_sec=0.1)
        time.sleep(0.1)
        
    if not verifier.received_commands:
        print("Error: No velocity commands received on /control/follow_command during Test 2!")
        sys.exit(1)
        
    last_cmd_test2 = verifier.received_commands[-1]
    print(f"Commanded vx: {last_cmd_test2.linear_x:.3f} (expected > 0)")
    print(f"Commanded vy: {last_cmd_test2.linear_y:.3f} (expected > 0)")
    print(f"Commanded yaw_rate: {last_cmd_test2.angular_yaw:.3f} (expected > 0)")
    
    if last_cmd_test2.linear_x <= 0.0 or last_cmd_test2.linear_y <= 0.0:
        print("[FAIL] Drone is not translating diagonally toward the offset")
        success = False
    else:
        print("[OK] Drone is translating diagonally toward the offset.")
        
    if last_cmd_test2.angular_yaw <= 0.0:
        print("[FAIL] Drone is not yawing positive to face the target at (20,20)")
        success = False
    else:
        print("[OK] Drone is yawing positive to face target.")

    # Test 3: Target near image boundary (bbox_center_x = 0.9)
    # Translation should be slowed/stopped by visibility_factor, yaw prioritized.
    print("\nRunning Test 3 (Target near image boundary)...")
    verifier.flush_commands()
    
    # Keep the same pose and targets as Test 2 but put target near image boundary (bbox_center_x = 0.9)
    for i in range(30):
        verifier.publish_tf(drone_pos, drone_yaw)
        verifier.publish_target(1, target_pos, target_vel, bbox=(0.93, 0.5))
        rclpy.spin_once(verifier, timeout_sec=0.1)
        time.sleep(0.1)
        
    if not verifier.received_commands:
        print("Error: No velocity commands received on /control/follow_command during Test 3!")
        sys.exit(1)
        
    last_cmd_boundary = verifier.received_commands[-1]
    print(f"Commanded vx: {last_cmd_boundary.linear_x:.3f} (expected to be small due to boundary constraint)")
    print(f"Commanded yaw_rate: {last_cmd_boundary.angular_yaw:.3f} (expected to remain active)")
    
    # Compare with Test 2 where target was centered
    if last_cmd_boundary.linear_x >= last_cmd_test2.linear_x * 0.5:
        print("[FAIL] Commanded vx was not significantly reduced near boundary")
        success = False
    else:
        print("[OK] Commanded vx was successfully reduced due to boundary constraints.")

    # Clean shutdown
    verifier.action_client.destroy()
    verifier.destroy_node()
    rclpy.shutdown()
    
    if success:
        print("\nALL CONTROLLER VERIFICATION TESTS PASSED SUCCESSFULLY!")
        sys.exit(0)
    else:
        print("\nSOME CONTROLLER VERIFICATION TESTS FAILED!")
        sys.exit(1)

if __name__ == '__main__':
    main()
