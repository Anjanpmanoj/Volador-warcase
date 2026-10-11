#!/usr/bin/env python3

import sys
import argparse
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

class CameraVerifier(Node):
    def __init__(self, mode):
        super().__init__('camera_verifier')
        self.mode = mode
        self.image_count = 0
        self.last_time = None
        self.durations = []
        
        topic = '/camera/image' if mode == 'gazebo' else '/camera'
        self.sub = self.create_subscription(
            Image,
            topic,
            self.image_callback,
            10
        )
        self.get_logger().info(f"Camera Verifier started for mode: {mode}")

    def image_callback(self, msg):
        current_time = time.time()
        self.image_count += 1
        if self.last_time is not None:
            self.durations.append(current_time - self.last_time)
        self.last_time = current_time

def main():
    parser = argparse.ArgumentParser(description="Verify Camera Abstraction Layer and Gazebo integration")
    parser.add_argument('--mode', type=str, required=True, choices=['mock', 'video', 'images', 'gazebo'],
                        help="Expected active camera mode")
    args = parser.parse_args()

    rclpy.init()
    node = CameraVerifier(args.mode)

    topic = '/camera/image' if args.mode == 'gazebo' else '/camera'

    # Let it spin for a few seconds to gather data
    test_duration = 5.0
    print(f"Spinning for {test_duration} seconds to collect {topic} messages...")
    start_time = time.time()
    while time.time() - start_time < test_duration:
        rclpy.spin_once(node, timeout_sec=0.1)

    success = True
    errors = []

    print("\n=== Camera Abstraction Layer Verification ===")
    
    # 1. Verify exactly one publisher on topic
    try:
        publishers = node.get_publishers_info_by_topic(topic)
        pub_count = len(publishers)
        print(f"Publishers on {topic}: {pub_count}")
        for p in publishers:
            print(f"  - Node: {p.node_name} (Namespace: {p.node_namespace})")
        
        if pub_count != 1:
            success = False
            errors.append(f"Expected exactly 1 publisher on {topic}, found {pub_count}")
        else:
            print(f"  [OK] Exactly one publisher found on {topic}.")
            pub = publishers[0]
            # Verify the publisher matches the selected mode
            if args.mode == 'gazebo':
                # Must be the restamp node
                if 'restamp' not in pub.node_name.lower():
                    success = False
                    errors.append(f"In gazebo mode, expected publisher node on /camera/image to be restamp, got: {pub.node_name}")
                else:
                    print(f"  [OK] Publisher is camera restamp node: {pub.node_name}")
            else:
                # Must be the camera_node
                if 'camera_node' not in pub.node_name.lower():
                    success = False
                    errors.append(f"In {args.mode} mode, expected publisher node to be camera_node, got: {pub.node_name}")
                else:
                    print(f"  [OK] Publisher is camera_node: {pub.node_name}")
    except Exception as e:
        success = False
        errors.append(f"Failed to query publishers: {str(e)}")

    # 2. Verify detector is subscribed to topic
    try:
        subscribers = node.get_subscriptions_info_by_topic(topic)
        detector_subscribed = False
        for s in subscribers:
            if 'detector_node' in s.node_name.lower():
                detector_subscribed = True
                print(f"  [OK] Detector node '{s.node_name}' is subscribed to {topic}.")
                break
        if not detector_subscribed:
            success = False
            errors.append(f"detector_node is NOT subscribed to {topic}!")
    except Exception as e:
        success = False
        errors.append(f"Failed to query subscribers: {str(e)}")

    # 3. Verify image rate and frame reception
    print(f"Total frames received: {node.image_count}")
    if node.image_count == 0:
        success = False
        errors.append(f"No images received on {topic}!")
    else:
        print(f"  [OK] Received images on {topic}.")
        if len(node.durations) > 0:
            avg_dt = sum(node.durations) / len(node.durations)
            fps = 1.0 / avg_dt if avg_dt > 0 else 0
            print(f"Average calculated FPS: {fps:.2f} (Sensor configured at 30 FPS; WSL RTF may reduce this)")
            
            if args.mode == 'gazebo':
                # Accept 5-45 FPS: WSL2 typically runs Gazebo at 40-60% real-time factor,
                # so a 30 Hz sensor realistically produces 12-18 FPS in WSL.
                if fps < 5.0 or fps > 45.0:
                    success = False
                    errors.append(f"Gazebo mode image rate is {fps:.2f} FPS, expected 5-45 FPS (WSL RTF-adjusted)")
                else:
                    print(f"  [OK] Image rate is {fps:.1f} FPS (WSL RTF-adjusted; sensor is 30 Hz).")

    print("\n==============================================")
    if success:
        print("CAMERA VERIFICATION SUCCESSFUL!")
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(0)
    else:
        print("CAMERA VERIFICATION FAILED!")
        for err in errors:
            print(f"  - {err}")
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

if __name__ == '__main__':
    main()
