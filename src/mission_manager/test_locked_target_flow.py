#!/usr/bin/env python3
"""
Verification suite for LOCKED TARGET state behavior.
Tests:
  1. Lock Target ID: selectTarget(ID=3) -> enters TRACK, operator_lock_active=True
  2. Takeover Prevention: other targets (ID=4) with higher confidence/size do NOT take over
  3. Temporary Disappearance & Rebind Immunity: ID=3 missing while ID=4 near old position -> holds TRACK, NO rebind
  4. Reacquisition: ID=3 returns with new position/bbox -> ID=3 reacquired with updated state
  5. Manual Unlock: selectTarget(ID=0) -> transitions to SEARCH, lock released
  6. Genuine Timeout: lock ID=5, target lost > track_lost_timeout -> transitions to SEARCH
"""

import sys
sys.path.append('/home/adhithyan/tank_ai_ws/install/messages/local/lib/python3.10/dist-packages')

import time
import rclpy
from rclpy.node import Node
from messages.msg import MissionState, SelectedTarget, SystemEvent, TrackedTargetArray, TrackedTarget, TargetHistory
from messages.srv import SelectTarget, ResumePatrol

class LockedTargetTester(Node):
    def __init__(self):
        super().__init__('locked_target_tester')
        self.latest_state = None
        self.latest_selected_target = None
        self.events_received = []

        self.create_subscription(MissionState, '/mission/state', self.state_cb, 10)
        self.create_subscription(SelectedTarget, '/mission/selected_target', self.selected_target_cb, 10)
        self.create_subscription(SystemEvent, '/system/events', self.event_cb, 10)

        self.tracked_pub = self.create_publisher(TrackedTargetArray, '/targets/tracked', 10)
        self.history_pub = self.create_publisher(TargetHistory, '/targets/history', 10)

        self.select_target_client = self.create_client(SelectTarget, '/mission/select_target')
        self.resume_patrol_client = self.create_client(ResumePatrol, 'resume_patrol')

    def state_cb(self, msg):
        self.latest_state = msg.current_state

    def selected_target_cb(self, msg):
        self.latest_selected_target = msg

    def event_cb(self, msg):
        self.events_received.append(msg)

def spin_for(node, duration):
    start = time.time()
    while time.time() - start < duration:
        rclpy.spin_once(node, timeout_sec=0.01)

def publish_target_history(tester, target_id):
    h = TargetHistory()
    h.header.stamp = tester.get_clock().now().to_msg()
    h.target_id = target_id
    tester.history_pub.publish(h)

def create_target(target_id, conf=0.8, x=5.0, y=5.0, z=0.0, cx=0.5, cy=0.5, w=0.2, h=0.2):
    t = TrackedTarget()
    t.target_id = target_id
    t.class_id = 1
    t.class_name = "tank"
    t.confidence = conf
    t.frame_id = "camera_frame"
    t.position.x = x
    t.position.y = y
    t.position.z = z
    t.bbox_center_x = cx
    t.bbox_center_y = cy
    t.bbox_width = w
    t.bbox_height = h
    return t

def run_tests():
    rclpy.init()
    tester = LockedTargetTester()

    print("\n========================================================")
    print("   LOCKED TARGET STATE COMPREHENSIVE VERIFICATION")
    print("========================================================")

    if not tester.select_target_client.wait_for_service(timeout_sec=5.0):
        print("FAIL: select_target service not available!")
        sys.exit(1)

    spin_for(tester, 1.0)
    print(f"Startup State: {tester.latest_state} (Expected 5 SEARCH)")
    assert tester.latest_state == 5, "Initial state must be 5 (SEARCH)"
    print("PASS: System initialized in SEARCH state.")

    # -------------------------------------------------------------------------
    # TEST 1: Lock Target ID=3
    # -------------------------------------------------------------------------
    print("\n--- Test 1: Lock Target ID=3 via SelectTarget Service ---")
    publish_target_history(tester, 3)
    t3 = create_target(3, conf=0.75, x=10.0, y=2.0)
    arr = TrackedTargetArray()
    arr.header.stamp = tester.get_clock().now().to_msg()
    arr.targets = [t3]
    tester.tracked_pub.publish(arr)
    spin_for(tester, 0.2)

    req = SelectTarget.Request()
    req.target_id = 3
    fut = tester.select_target_client.call_async(req)
    rclpy.spin_until_future_complete(tester, fut, timeout_sec=2.0)
    assert fut.done() and fut.result().success, "SelectTarget(3) failed"
    spin_for(tester, 0.5)

    print(f"State: {tester.latest_state} (Expected 2 TRACK)")
    assert tester.latest_state == 2, "State must be 2 (TRACK)"
    sel = tester.latest_selected_target
    assert sel is not None, "Selected target msg must be present"
    assert sel.target_id == 3, f"Selected target_id must be 3, got {sel.target_id}"
    assert sel.operator_lock_active == True, "operator_lock_active must be True"
    assert sel.valid == True, "valid must be True"
    print("PASS: Target 3 successfully locked in TRACK state.")

    # -------------------------------------------------------------------------
    # TEST 2: Other targets must NOT take over guidance
    # -------------------------------------------------------------------------
    print("\n--- Test 2: Other Targets (Higher Conf/Proximity) Must NOT Take Over ---")
    t4 = create_target(4, conf=0.99, x=5.0, y=1.0)  # Much higher confidence and closer
    arr = TrackedTargetArray()
    arr.header.stamp = tester.get_clock().now().to_msg()
    arr.targets = [t3, t4]

    # Publish for 2 seconds
    for _ in range(20):
        arr.header.stamp = tester.get_clock().now().to_msg()
        tester.tracked_pub.publish(arr)
        spin_for(tester, 0.1)

    sel = tester.latest_selected_target
    print(f"Active Target ID: {sel.target_id} (Target 4 conf: 0.99, Target 3 conf: 0.75)")
    assert sel.target_id == 3, f"Target switched to {sel.target_id}! Must remain 3"
    assert tester.latest_state == 2, "State must remain 2 (TRACK)"
    print("PASS: Higher-confidence vehicle did NOT take over locked target guidance.")

    # -------------------------------------------------------------------------
    # TEST 3: Temporary Disappearance & Rebind Immunity
    # -------------------------------------------------------------------------
    print("\n--- Test 3: Temporary Disappearance & Rebind Immunity ---")
    print("Target 3 temporarily disappears; Target 4 placed at Target 3's position (10.0, 2.0)...")
    # Place target 4 right at target 3's last known location to test that rebind does NOT occur!
    t4_near = create_target(4, conf=0.95, x=10.1, y=2.1)
    arr_no_t3 = TrackedTargetArray()
    arr_no_t3.targets = [t4_near]

    # Publish for 2.0 seconds (well within 5.0s timeout)
    for _ in range(20):
        arr_no_t3.header.stamp = tester.get_clock().now().to_msg()
        tester.tracked_pub.publish(arr_no_t3)
        spin_for(tester, 0.1)

    sel = tester.latest_selected_target
    print(f"State during loss: {tester.latest_state} (Expected 2 TRACK)")
    print(f"Active Target during loss: {sel.target_id} (Expected 3)")
    assert tester.latest_state == 2, "State must remain TRACK during temporary loss"
    assert sel.target_id == 3, f"Target ID rebound to {sel.target_id}! Rebind bug detected!"
    assert sel.operator_lock_active == True, "operator_lock_active must remain True"
    print("PASS: System held TRACK on Target 3 without rebinding to nearby track.")

    # -------------------------------------------------------------------------
    # TEST 4: Reacquisition preserves ID and updates bbox/position
    # -------------------------------------------------------------------------
    print("\n--- Test 4: Reacquisition of Locked Target with Updated Position/Bbox ---")
    t3_moved = create_target(3, conf=0.85, x=12.5, y=3.5, z=0.0, cx=0.7, cy=0.6, w=0.3, h=0.25)
    arr_reacquire = TrackedTargetArray()
    arr_reacquire.targets = [t3_moved, t4]

    for _ in range(10):
        arr_reacquire.header.stamp = tester.get_clock().now().to_msg()
        tester.tracked_pub.publish(arr_reacquire)
        spin_for(tester, 0.1)

    sel = tester.latest_selected_target
    print(f"Reacquired Target ID: {sel.target_id}")
    print(f"Operator Lock Active: {sel.operator_lock_active}")
    assert sel.target_id == 3, f"Reacquired target_id must be 3, got {sel.target_id}"
    assert sel.operator_lock_active == True, "operator_lock_active must remain True"
    assert sel.valid == True, "valid must be True"
    print("PASS: Target 3 successfully reacquired with preserved ID and lock.")

    # -------------------------------------------------------------------------
    # TEST 5: Manual Unlock (target_id = 0)
    # -------------------------------------------------------------------------
    print("\n--- Test 5: Manual Unlock via SelectTarget(0) ---")
    # Stop publishing targets so we can observe the SEARCH state stably
    arr_empty = TrackedTargetArray()
    arr_empty.header.stamp = tester.get_clock().now().to_msg()
    tester.tracked_pub.publish(arr_empty)
    spin_for(tester, 0.1)

    unlock_req = SelectTarget.Request()
    unlock_req.target_id = 0
    unlock_fut = tester.select_target_client.call_async(unlock_req)
    rclpy.spin_until_future_complete(tester, unlock_fut, timeout_sec=2.0)
    assert unlock_fut.done() and unlock_fut.result().success, "SelectTarget(0) failed"

    spin_for(tester, 0.5)
    print(f"State after unlock: {tester.latest_state} (Expected 5 SEARCH)")
    assert tester.latest_state == 5, f"State must be 5 (SEARCH), got {tester.latest_state}"
    sel = tester.latest_selected_target
    assert sel.operator_lock_active == False, "operator_lock_active must be False"
    assert sel.target_id == 0 or sel.valid == False, "active target must be invalidated"
    print("PASS: Target lock released on target_id=0, returned to SEARCH.")

    # Now verify multi-target selection is re-enabled: publish Target 4 and verify auto-selection
    print("Verifying multi-target auto-selection resumes...")
    publish_target_history(tester, 4)
    t4 = create_target(4, conf=0.92, x=6.0, y=3.0)
    arr_t4 = TrackedTargetArray()
    arr_t4.header.stamp = tester.get_clock().now().to_msg()
    arr_t4.targets = [t4]
    for _ in range(10):
        arr_t4.header.stamp = tester.get_clock().now().to_msg()
        tester.tracked_pub.publish(arr_t4)
        spin_for(tester, 0.1)

    sel = tester.latest_selected_target
    print(f"State after multi-target detection: {tester.latest_state} (Expected 2 TRACK)")
    print(f"Auto-selected Target ID: {sel.target_id if sel else None}")
    assert tester.latest_state == 2, "Must transition to TRACK on target detection"
    assert sel.target_id == 4, f"Auto-selection should pick Target 4, got {sel.target_id}"
    assert sel.operator_lock_active == False, "operator_lock_active should be False for auto-selected target"
    print("PASS: Multi-target auto-assignment successfully resumed.")

    # -------------------------------------------------------------------------
    # TEST 6: Genuine Target-Loss Timeout to SEARCH
    # -------------------------------------------------------------------------
    print("\n--- Test 6: Genuine Target-Loss Timeout to SEARCH ---")
    publish_target_history(tester, 5)
    t5 = create_target(5, conf=0.8, x=8.0, y=8.0)
    arr = TrackedTargetArray()
    arr.header.stamp = tester.get_clock().now().to_msg()
    arr.targets = [t5]
    tester.tracked_pub.publish(arr)
    spin_for(tester, 0.2)

    # Lock Target 5
    req = SelectTarget.Request()
    req.target_id = 5
    fut = tester.select_target_client.call_async(req)
    rclpy.spin_until_future_complete(tester, fut, timeout_sec=2.0)
    assert fut.done() and fut.result().success, "SelectTarget(5) failed"
    spin_for(tester, 0.5)
    assert tester.latest_state == 2, "Must be in TRACK after locking Target 5"
    print("Target 5 locked. Now removing all targets...")

    # Stop publishing target 5, publish empty array
    arr_empty = TrackedTargetArray()
    for _ in range(65):  # 6.5s > 5.0s timeout
        arr_empty.header.stamp = tester.get_clock().now().to_msg()
        tester.tracked_pub.publish(arr_empty)
        spin_for(tester, 0.1)

    print(f"State after timeout: {tester.latest_state} (Expected 5 SEARCH)")
    assert tester.latest_state == 5, f"State must transition to SEARCH after timeout, got {tester.latest_state}"
    sel = tester.latest_selected_target
    assert sel.operator_lock_active == False, "operator_lock_active must be cleared after timeout"
    print("PASS: Genuine timeout correctly transitions to SEARCH and clears lock.")

    print("\n========================================================")
    print("   ALL LOCKED-TARGET BEHAVIOR TESTS PASSED (6/6)!")
    print("========================================================")
    sys.exit(0)

if __name__ == '__main__':
    run_tests()
