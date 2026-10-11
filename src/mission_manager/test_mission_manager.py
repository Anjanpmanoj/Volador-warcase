#!/usr/bin/env python3
import sys
# Ensure ROS 2 python bindings are in the path
sys.path.append('/home/adhithyan/tank_ai_ws/install/messages/local/lib/python3.10/dist-packages')

import time
import rclpy
from rclpy.node import Node
from messages.msg import MissionState, SelectedTarget, SystemEvent, TrackedTargetArray, TrackedTarget, TargetHistory
from messages.srv import SelectTarget, ResumePatrol

class MissionManagerTester(Node):
    def __init__(self):
        super().__init__('mission_manager_tester')
        self.get_logger().info('Initializing Mission Manager Tester...')

        # State tracking
        self.latest_state = None
        self.latest_selected_target = None
        self.events_received = []

        # Subscriptions
        self.create_subscription(MissionState, '/mission/state', self.state_cb, 10)
        self.create_subscription(SelectedTarget, '/mission/selected_target', self.selected_target_cb, 10)
        self.create_subscription(SystemEvent, '/system/events', self.event_cb, 10)

        # Publishers
        self.tracked_pub = self.create_publisher(TrackedTargetArray, '/targets/tracked', 10)
        self.history_pub = self.create_publisher(TargetHistory, '/targets/history', 10)

        # Clients
        self.select_target_client = self.create_client(SelectTarget, '/mission/select_target')
        self.resume_patrol_client = self.create_client(ResumePatrol, 'resume_patrol')

    def state_cb(self, msg):
        self.get_logger().info(f"State Callback Received: {msg.current_state}")
        self.latest_state = msg.current_state

    def selected_target_cb(self, msg):
        self.latest_selected_target = msg

    def event_cb(self, msg):
        self.events_received.append(msg)
        self.get_logger().info(f"SystemEvent Received: event_type={msg.event_type}, desc={msg.description}")

def spin_for(node, duration):
    start = time.time()
    while time.time() - start < duration:
        rclpy.spin_once(node, timeout_sec=0.01)

def run_tests():
    rclpy.init()
    tester = MissionManagerTester()

    print("\n=== STARTING MISSION MANAGER VERIFICATION ===")

    # Wait for the publishers and services to be available
    print("Waiting for mission_manager node to start and advertise services...")
    if not tester.select_target_client.wait_for_service(timeout_sec=5.0):
        print("FAIL: select_target service not available! Is mission_manager_node running?")
        sys.exit(1)
    
    # Wait for initial topics
    time.sleep(1.0)
    rclpy.spin_once(tester, timeout_sec=0.1)

    print(f"Initial State: {tester.latest_state} (Expected 5 for SEARCH because no targets exist on startup)")
    if tester.latest_state != 5:
        print("FAIL: Node did not transition to SEARCH state on startup when no targets exist!")
        sys.exit(1)
    print("OK: Node transitioned to SEARCH state on startup")

    # Test 1: Publish history and tracked targets, verify automatic selection and transition to TRACK (state 2)
    print("\n--- Test 1: Automatic target selection on track availability ---")
    t1 = TrackedTarget()
    t1.target_id = 1
    t1.class_id = 10
    t1.confidence = 0.8
    t1.frame_id = "camera_frame"

    t2 = TrackedTarget()
    t2.target_id = 2
    t2.class_id = 10
    t2.confidence = 0.9  # Higher confidence
    t2.frame_id = "camera_frame"

    # Publish target history to make them valid
    h1 = TargetHistory()
    h1.header.stamp = tester.get_clock().now().to_msg()
    h1.target_id = 1
    tester.history_pub.publish(h1)

    h2 = TargetHistory()
    h2.header.stamp = tester.get_clock().now().to_msg()
    h2.target_id = 2
    tester.history_pub.publish(h2)

    # Publish tracked array
    arr = TrackedTargetArray()
    arr.header.stamp = tester.get_clock().now().to_msg()
    arr.targets = [t1, t2]
    tester.tracked_pub.publish(arr)

    # Spin to process callbacks
    spin_for(tester, 1.5)

    print(f"Current State: {tester.latest_state} (Expected 2 for TRACK)")
    if tester.latest_state != 2:
        print("FAIL: Node did not transition to TRACK state!")
        sys.exit(1)
    print("OK: State transitioned to TRACK")

    print(f"Selected Target: ID={tester.latest_selected_target.target_id if tester.latest_selected_target else 'None'} "
          f"confidence={tester.latest_selected_target.confidence if tester.latest_selected_target else 0.0}")
    if not tester.latest_selected_target or tester.latest_selected_target.target_id != 2:
        print("FAIL: Selected target is not target ID 2 (which has higher confidence)!")
        sys.exit(1)
    print("OK: Highest confidence target selected successfully!")

    # Test 2: Call resume_patrol (clear mission) and check if it goes to IDLE
    print("\n--- Test 2: Operator clearing mission / resume patrol ---")
    req = ResumePatrol.Request()
    future = tester.resume_patrol_client.call_async(req)
    rclpy.spin_until_future_complete(tester, future, timeout_sec=2.0)
    
    if not future.done() or not future.result().success:
        print("FAIL: resume_patrol service call failed!")
        sys.exit(1)

    spin_for(tester, 1.0)

    print(f"Current State: {tester.latest_state} (Expected 0 for IDLE)")
    if tester.latest_state != 0:
        print("FAIL: Node did not return to IDLE state after resume_patrol!")
        sys.exit(1)
    print("OK: State returned to IDLE")
    print(f"Selected Target Valid: {tester.latest_selected_target.valid} (Expected False)")
    if tester.latest_selected_target.valid:
        print("FAIL: Selected target is still valid after clearing!")
        sys.exit(1)
    print("OK: Selected target invalidated successfully")

    # Test 3: Operator manually select target 1
    print("\n--- Test 3: Operator manual target selection ---")
    
    # Publish fresh targets and histories so the target is fresh when selected
    h1 = TargetHistory()
    h1.header.stamp = tester.get_clock().now().to_msg()
    h1.target_id = 1
    tester.history_pub.publish(h1)

    t1 = TrackedTarget()
    t1.target_id = 1
    t1.class_id = 10
    t1.confidence = 0.8
    t1.frame_id = "camera_frame"

    arr = TrackedTargetArray()
    arr.header.stamp = tester.get_clock().now().to_msg()
    arr.targets = [t1]
    tester.tracked_pub.publish(arr)

    # Let the node process the fresh target track
    spin_for(tester, 0.2)

    select_req = SelectTarget.Request()
    select_req.target_id = 1
    select_future = tester.select_target_client.call_async(select_req)
    rclpy.spin_until_future_complete(tester, select_future, timeout_sec=2.0)

    if not select_future.done() or not select_future.result().success:
        print("FAIL: select_target service call failed!")
        sys.exit(1)

    spin_for(tester, 1.0)

    print(f"Current State: {tester.latest_state} (Expected 2 for TRACK)")
    if tester.latest_state != 2:
        print("FAIL: Node did not transition to TRACK state after manual selection!")
        sys.exit(1)
    print(f"Selected Target: ID={tester.latest_selected_target.target_id}")
    if not tester.latest_selected_target or tester.latest_selected_target.target_id != 1:
        print("FAIL: Selected target is not target ID 1!")
        sys.exit(1)
    print("OK: Manual target selection and transition to TRACK succeeded")

    # Test 4: Lose the target, verify immediate transition to SEARCH (state 5)
    print("\n--- Test 4: Target loss transition to SEARCH ---")
    arr_empty = TrackedTargetArray()
    arr_empty.header.stamp = tester.get_clock().now().to_msg()
    tester.tracked_pub.publish(arr_empty)

    spin_for(tester, 6.0)

    print(f"Current State: {tester.latest_state} (Expected 5 for SEARCH)")
    if tester.latest_state != 5:
        print("FAIL: Node did not transition to SEARCH state on target loss!")
        sys.exit(1)
    print("OK: State transitioned to SEARCH on target loss")

    # Test 5: Verify remaining in SEARCH after search timeout
    print("\n--- Test 5: Remain in SEARCH after search timeout ---")
    print("Waiting 3.0 seconds (timeout is 2.0s)...")
    spin_for(tester, 3.0)

    print(f"Current State: {tester.latest_state} (Expected 5 for SEARCH)")
    if tester.latest_state != 5:
        print("FAIL: Node exited SEARCH state after timeout!")
        sys.exit(1)
    print("OK: Node remained in SEARCH state after timeout")

    print("\nALL VERIFICATION TESTS PASSED SUCCESSFULLY!")
    sys.exit(0)

if __name__ == '__main__':
    run_tests()
