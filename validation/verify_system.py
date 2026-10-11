#!/usr/bin/env python3

import sys
import time
import rclpy
from rclpy.node import Node
import tf2_ros
from px4_interface.msg import TelemetryState
from messages.msg import MissionState, DetectionArray, TrackedTargetArray
from mavros_msgs.msg import State as MavrosState

class SystemVerifier(Node):
    def __init__(self):
        super().__init__('system_verifier')
        self.get_logger().info('Initializing System Verification Script...')
        
        # Track topics received
        self.telemetry_count = 0
        self.mavros_state_count = 0
        self.detections_count = 0
        self.tracked_count = 0
        
        # Subscriptions
        self.create_subscription(TelemetryState, '/telemetry/state', self.telemetry_cb, 10)
        self.create_subscription(MavrosState, '/mavros/state', self.mavros_state_cb, 10)
        self.create_subscription(DetectionArray, '/targets/detections', self.detections_cb, 10)
        self.create_subscription(TrackedTargetArray, '/targets/tracked', self.tracked_cb, 10)
        
        # TF Buffer
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def telemetry_cb(self, msg):
        self.telemetry_count += 1

    def mavros_state_cb(self, msg):
        self.mavros_state_count += 1

    def detections_cb(self, msg):
        self.detections_count += 1

    def tracked_cb(self, msg):
        self.tracked_count += 1

def run_verification():
    rclpy.init()
    node = SystemVerifier()
    
    # Wait for nodes to spin up
    print("Waiting 10 seconds for system nodes and topics to initialize...")
    
    # Spin node in background for rate accumulation
    start_time = time.time()
    while time.time() - start_time < 10.0:
        rclpy.spin_once(node, timeout_sec=0.1)

    print("\n================ SYSTEM VERIFICATION REPORT ================")
    
    success = True
    errors = []

    # 1. Check Node Availability
    print("\n--- Checking Active Nodes ---")
    node_names = node.get_node_names()
    required_nodes = [
        'px4_interface_node',
        'operator_interface_node',
        'detector_node',
        'tracker_node',
        'mission_manager',
        'navigation_controller_node',
        'follow_controller_node',
        'target_database_node',
        'debug_visualization_node',
        'robot_state_publisher',
        'foxglove_bridge',
        'mavros'
    ]
    for rn in required_nodes:
        if rn in node_names:
            print(f"  [OK] Node: /{rn}")
        else:
            # Check for namespace or exact match
            matched = [n for n in node_names if rn in n]
            if matched:
                print(f"  [OK] Node: {matched[0]}")
            else:
                print(f"  [FAIL] Node: /{rn} is NOT RUNNING!")
                success = False
                errors.append(f"Missing node: /{rn}")

    # 2. Check Topic Availability & Type
    print("\n--- Checking Topic Types & Publishing ---")
    topic_info = node.get_topic_names_and_types()
    topic_dict = {t[0]: t[1][0] for t in topic_info}
    
    required_topics = {
        '/camera/image': 'sensor_msgs/msg/Image',
        '/detector/annotated_image': 'sensor_msgs/msg/Image',
        '/targets/detections': 'messages/msg/DetectionArray',
        '/targets/tracked': 'messages/msg/TrackedTargetArray',
        '/targets/history': 'messages/msg/TargetHistory',
        '/mission/state': 'messages/msg/MissionState',
        '/telemetry/state': 'px4_interface/msg/TelemetryState',
        '/system/events': 'messages/msg/SystemEvent',
        '/vehicle/command': 'messages/msg/VelocityCommand'
    }
    
    for t_name, t_type in required_topics.items():
        if t_name in topic_dict:
            # Check type
            if t_type in topic_dict[t_name]:
                print(f"  [OK] Topic: {t_name} ({t_type})")
            else:
                print(f"  [FAIL] Topic: {t_name} type mismatch! Expected {t_type}, got {topic_dict[t_name]}")
                success = False
                errors.append(f"Topic type mismatch: {t_name}")
        else:
            print(f"  [FAIL] Topic: {t_name} is NOT AVAILABLE!")
            success = False
            errors.append(f"Missing topic: {t_name}")

    # 3. Check Publishing Rates
    print("\n--- Checking Message Rates (over 10s window) ---")
    tel_rate = node.telemetry_count / 10.0
    mav_rate = node.mavros_state_count / 10.0
    print(f"  Telemetry (/telemetry/state) rate: {tel_rate:.1f} Hz (received {node.telemetry_count})")
    print(f"  MAVROS (/mavros/state) rate: {mav_rate:.1f} Hz (received {node.mavros_state_count})")
    
    if node.telemetry_count == 0:
        print("  [FAIL] No messages received on /telemetry/state!")
        success = False
        errors.append("No publication on /telemetry/state")
    if node.mavros_state_count == 0:
        print("  [FAIL] No messages received on /mavros/state!")
        success = False
        errors.append("No publication on /mavros/state (MAVROS not connected to PX4?)")

    # 4. Check Services
    print("\n--- Checking Services ---")
    services_list = [s[0] for s in node.get_service_names_and_types()]
    required_services = [
        '/select_target',
        '/resume_patrol'
    ]
    for rs in required_services:
        # Check namespace matching or exact matching
        matched = [s for s in services_list if rs in s]
        if matched:
            print(f"  [OK] Service: {matched[0]}")
        else:
            print(f"  [FAIL] Service: {rs} is NOT AVAILABLE!")
            success = False
            errors.append(f"Missing service: {rs}")

    # 5. Check TF Tree
    print("\n--- Checking TF Tree (world -> base_link) ---")
    try:
        if node.tf_buffer.can_transform('world', 'base_link', rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=1.0)):
            tx = node.tf_buffer.lookup_transform('world', 'base_link', rclpy.time.Time())
            print(f"  [OK] TF world -> base_link found! Position: [{tx.transform.translation.x:.2f}, {tx.transform.translation.y:.2f}, {tx.transform.translation.z:.2f}]")
        else:
            print("  [FAIL] TF world -> base_link is not available!")
            success = False
            errors.append("TF world -> base_link lookup timed out")
    except Exception as e:
        print(f"  [FAIL] TF world -> base_link exception: {str(e)}")
        success = False
        errors.append(f"TF Exception: {str(e)}")

    print("\n============================================================")
    if success:
        print("SYSTEM VERIFICATION SUCCESSFUL: All components operational!")
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(0)
    else:
        print("SYSTEM VERIFICATION FAILED: Missing or degraded components!")
        print("Errors:")
        for err in errors:
            print(f"  - {err}")
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

if __name__ == '__main__':
    run_verification()
