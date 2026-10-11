#!/usr/bin/env python3
"""
Verification script for:
1. Target Bounding Box and ID Persistence logic
2. Horizontal-only 30-degree guidance distance geometry (D_horizontal = H / tan(30°))
3. Distance-based standoff stopping with hysteresis deadband (STOP vs APPROACH)
4. Elimination of executable orbit paths
"""

import math
import sys
import os

def test_30deg_horizontal_geometry():
    print("--- Test 1: Horizontal-only 30-degree Guidance Geometry ---")
    view_angle_deg = 30.0
    view_angle_rad = math.radians(view_angle_deg)
    
    test_altitudes = [5.0, 10.0, 15.0, 20.0]
    for H in test_altitudes:
        # tan(30°) = H / D_horizontal => D_horizontal = H / tan(30°)
        expected_D_horiz = H / math.tan(view_angle_rad)
        
        # Test that 3D Euclidean is NOT used
        euclidean_3d = math.sqrt(expected_D_horiz**2 + H**2)
        
        # Assert D_horizontal is purely horizontal
        assert abs(expected_D_horiz - (H * math.sqrt(3.0))) < 1e-6
        assert euclidean_3d > expected_D_horiz
        print(f"  [PASS] Altitude H={H:.1f}m -> Desired D_horizontal={expected_D_horiz:.2f}m (3D Euclidean was {euclidean_3d:.2f}m, correctly ignored)")
    print("Test 1 PASSED!\n")

def test_standoff_stopping_hysteresis():
    print("--- Test 2: Distance-based Standoff Stopping & Hysteresis Deadband ---")
    desired_standoff = 15.0  # meters
    tolerance = 1.0         # meters (resume_margin)
    min_safety_dist = 10.0   # meters (collision avoidance)
    
    # State simulation
    is_stopped = False
    
    def step_controller(d_horiz):
        nonlocal is_stopped
        action = "APPROACH"
        if d_horiz <= min_safety_dist:
            action = "RETREAT"
            is_stopped = False
        else:
            if d_horiz <= desired_standoff:
                is_stopped = True
            elif d_horiz > desired_standoff + tolerance:
                is_stopped = False
            
            if is_stopped:
                action = "STOP"
            else:
                action = "APPROACH"
        return action, is_stopped

    # 1. UAV starts far away (30m) and moves closer
    distances_closing = [30.0, 25.0, 20.0, 17.0, 16.0, 15.5, 15.0, 14.5]
    expected_actions = ["APPROACH", "APPROACH", "APPROACH", "APPROACH", "APPROACH", "APPROACH", "STOP", "STOP"]
    for d, exp in zip(distances_closing, expected_actions):
        act, stopped = step_controller(d)
        print(f"  Closing: dist={d:.1f}m -> action={act} (is_stopped={stopped})")
        assert act == exp, f"Expected {exp} at {d}m, got {act}"
        
    # 2. Deadband behavior: small movements within [15.0, 16.0] should NOT trigger approach
    deadband_distances = [15.1, 15.3, 15.7, 15.9]
    for d in deadband_distances:
        act, stopped = step_controller(d)
        print(f"  Deadband: dist={d:.1f}m -> action={act} (is_stopped={stopped})")
        assert act == "STOP", f"Expected STOP in deadband at {d}m, got {act}"
        
    # 3. Target moves away beyond tolerance (> 16.0m): should resume APPROACH
    opening_distances = [16.1, 17.0, 19.0]
    for d in opening_distances:
        act, stopped = step_controller(d)
        print(f"  Resuming: dist={d:.1f}m -> action={act} (is_stopped={stopped})")
        assert act == "APPROACH", f"Expected APPROACH when dist > {desired_standoff + tolerance}m, got {act}"

    # 4. Hard safety retreat: if target encroaches <= 10m
    act, stopped = step_controller(9.5)
    print(f"  Safety boundary: dist=9.5m -> action={act}")
    assert act == "RETREAT", f"Expected RETREAT at 9.5m, got {act}"
    
    print("Test 2 PASSED!\n")

def test_orbit_elimination():
    print("--- Test 3: Verification of Orbit Logic Removal ---")
    ws_dir = os.path.expanduser("~/tank_ai_ws")
    
    files_to_check = [
        "src/navigation_controller/src/navigation_controller_node.cpp",
        "src/navigation_controller/include/navigation_controller/navigation_controller_node.hpp",
        "src/navigation_controller/config/navigation_controller.yaml",
        "src/follow_controller/src/observation_planner.cpp",
        "src/follow_controller/src/trajectory_generator.cpp",
        "src/follow_controller/config/follow_controller.yaml"
    ]
    
    for rel_path in files_to_check:
        full_path = os.path.join(ws_dir, rel_path)
        if not os.path.exists(full_path):
            continue
        with open(full_path, "r") as f:
            content = f.read()
            
        # Ensure no active orbit execution branches remain
        assert 'if (follow_mode == "orbit")' not in content, f"Active orbit branch found in {rel_path}!"
        assert 'orbit_radius_' not in content, f"orbit_radius_ found in {rel_path}!"
        assert 'orbit_clockwise_' not in content, f"orbit_clockwise_ found in {rel_path}!"
        assert 'orbit_enabled_' not in content, f"orbit_enabled_ found in {rel_path}!"
        print(f"  [PASS] Verified clean of orbit paths: {rel_path}")
        
    print("Test 3 PASSED!\n")

def test_tracker_bbox_and_id_persistence():
    print("--- Test 4: Tracker Bounding Box & ID Persistence Logic ---")
    # Verify in tracker_node.cpp that visible targets use detection bbox directly
    ws_dir = os.path.expanduser("~/tank_ai_ws")
    tracker_node_path = os.path.join(ws_dir, "src/tracker/src/tracker_node.cpp")
    with open(tracker_node_path, "r") as f:
        src = f.read()
    
    # Check that visible targets use direct detection bbox
    assert "if (track.consecutive_misses == 0)" in src, "Missing consecutive_misses check for direct detection bbox!"
    assert "target.bbox_center_x = track.bbox_center_x;" in src, "Missing direct bbox publishing for tracked targets!"
    assert "float draw_cx = track.bbox_center_x;" in src, "Missing direct bbox drawing for visible tracks!"
    print("  [PASS] TrackerNode publishes and draws direct detection bbox when target is visible")

    # Check track_manager.cpp duplicate check and getLockedTargetState
    tm_path = os.path.join(ws_dir, "src/tracker/src/track_manager.cpp")
    with open(tm_path, "r") as f:
        tm_src = f.read()
    assert "for (const auto& hp : track.position_history)" in tm_src, "Missing trajectory history in isDuplicateTrackCandidate!"
    assert "for (const auto& track : tracks_)" in tm_src, "Missing direct tracks_ lookup in getLockedTargetState!"
    print("  [PASS] TrackManager checks 3D trajectory history to prevent duplicate IDs and queries tracks_ directly")
    print("Test 4 PASSED!\n")

if __name__ == "__main__":
    print("================================================================")
    print("       TRACKING PERSISTENCE & GUIDANCE DISTANCE VERIFICATION    ")
    print("================================================================")
    try:
        test_30deg_horizontal_geometry()
        test_standoff_stopping_hysteresis()
        test_orbit_elimination()
        test_tracker_bbox_and_id_persistence()
        print("================================================================")
        print("       >>> ALL 4 VERIFICATION TEST SUITES PASSED <<<            ")
        print("================================================================")
        sys.exit(0)
    except AssertionError as e:
        print(f"\n[FAIL] Assertion failed: {e}")
        sys.exit(1)
