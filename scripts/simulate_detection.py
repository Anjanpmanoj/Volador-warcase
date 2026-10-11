#!/usr/bin/env python3

import sys
import time
import rclpy
from rclpy.node import Node
from messages.msg import DetectionArray, Detection, SystemEvent
from messages.srv import SelectTarget, ResumePatrol

def main():
    rclpy.init()
    node = Node('simulate_detection_node')
    
    pub = node.create_publisher(DetectionArray, '/targets/detections', 10)
    event_pub = node.create_publisher(SystemEvent, '/system/events', 10)
    
    # Wait for connections
    time.sleep(1.0)
    
    # 1. Publish TARGET_DETECTED event to kick off state machine transition from PATROL -> DETECT
    print("Publishing TARGET_DETECTED event...")
    ev = SystemEvent()
    ev.header.stamp = node.get_clock().now().to_msg()
    ev.interface_version = 1
    ev.event_type = 0 # TARGET_DETECTED
    ev.target_id = 0
    ev.source_node = node.get_name()
    ev.description = "Simulated target detected by camera"
    event_pub.publish(ev)
    
    time.sleep(0.5)

    # 2. Publish target detection (this will cause database to register the track and send TRACK_CREATED, moving to TRACK)
    print("Publishing simulated target detection at (2.0, 2.0, 0.0) for 5 seconds...")
    start_time = time.time()
    while time.time() - start_time < 5.0:
        det_arr = DetectionArray()
        det_arr.header.stamp = node.get_clock().now().to_msg()
        det_arr.header.frame_id = 'world'
        det_arr.interface_version = 1
        
        det = Detection()
        det.header.stamp = det_arr.header.stamp
        det.header.frame_id = 'world'
        det.interface_version = 1
        det.source_id = 'camera'
        det.class_id = 0
        det.class_name = 'tank'
        det.confidence = 0.9
        det.bbox_center_x = 0.5
        det.bbox_center_y = 0.5
        det.bbox_width = 0.1
        det.bbox_height = 0.1
        det.has_position = True
        det.position_3d.x = 2.0
        det.position_3d.y = 2.0
        det.position_3d.z = 0.0
        det.frame_id = 'world'
        
        det_arr.detections.append(det)
        pub.publish(det_arr)
        
        time.sleep(0.1)

    # 3. Select target ID 1 using service (moves to FOLLOW)
    print("\nCalling select_target service for Target ID 1...")
    client = node.create_client(SelectTarget, '/mission/select_target')
    if not client.wait_for_service(timeout_sec=2.0):
        print("select_target service not available!")
    else:
        req = SelectTarget.Request()
        req.target_id = 1
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future)
        res = future.result()
        print(f"Service Response: success={res.success}, message={res.message}")

    # 4. Publish detection again to simulate active follow tracking
    print("\nPublishing detection again for 5 seconds (simulating following target)...")
    start_time = time.time()
    while time.time() - start_time < 5.0:
        det_arr = DetectionArray()
        det_arr.header.stamp = node.get_clock().now().to_msg()
        det_arr.header.frame_id = 'world'
        det_arr.interface_version = 1
        
        det = Detection()
        det.header.stamp = det_arr.header.stamp
        det.header.frame_id = 'world'
        det.interface_version = 1
        det.source_id = 'camera'
        det.class_id = 0
        det.class_name = 'tank'
        det.confidence = 0.9
        det.bbox_center_x = 0.5
        det.bbox_center_y = 0.5
        det.bbox_width = 0.1
        det.bbox_height = 0.1
        det.has_position = True
        det.position_3d.x = 2.0
        det.position_3d.y = 2.0
        det.position_3d.z = 0.0
        det.frame_id = 'world'
        
        det_arr.detections.append(det)
        pub.publish(det_arr)
        
        time.sleep(0.1)

    # 5. Stop publishing to trigger TARGET_LOST, REACQUIRE and SEARCH
    print("\nStopping detections (simulating target lost)...")
    print("Waiting 10 seconds to observe transition from FOLLOW -> REACQUIRE -> SEARCH...")
    time.sleep(10.0)

    # 6. Resume patrol using service (moves to RETURN_TO_PATROL -> PATROL)
    print("\nCalling resume_patrol service to return to PATROL state...")
    client2 = node.create_client(ResumePatrol, '/resume_patrol')
    if not client2.wait_for_service(timeout_sec=2.0):
        print("resume_patrol service not available!")
    else:
        req2 = ResumePatrol.Request()
        future2 = client2.call_async(req2)
        rclpy.spin_until_future_complete(node, future2)
        res2 = future2.result()
        print(f"Service Response: success={res2.success}, message={res2.message}")

    print("\nSimulation scenario completed!")
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
