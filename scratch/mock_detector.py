#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
from messages.msg import DetectionArray, Detection
from geometry_msgs.msg import Point

class MockDetector(Node):
    def __init__(self):
        super().__init__('mock_detector_node')
        self.bridge = CvBridge()
        self.pub = self.create_publisher(DetectionArray, '/targets/detections', 10)
        self.sub = self.create_subscription(Image, '/camera', self.image_cb, 10)
        self.get_logger().info("Mock Detector Node Initialized. Listening on /camera and publishing to /targets/detections.")

    def image_cb(self, msg):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"Failed to convert image: {e}")
            return
        
        # Red mask
        # Since CV2 is BGR: B = channel 0, G = channel 1, R = channel 2
        b = cv_img[:, :, 0]
        g = cv_img[:, :, 1]
        r = cv_img[:, :, 2]
        
        # Red circle is pure red (0, 0, 255)
        mask = (r > 200) & (g < 50) & (b < 50)
        
        detections = []
        y_indices, x_indices = np.where(mask)
        if len(x_indices) > 0:
            x_min, x_max = float(np.min(x_indices)), float(np.max(x_indices))
            y_min, y_max = float(np.min(y_indices)), float(np.max(y_indices))
            
            cx = (x_min + x_max) / 2.0
            cy = (y_min + y_max) / 2.0
            w = x_max - x_min
            h = y_max - y_min
            
            det = Detection()
            det.header = msg.header
            det.interface_version = 1
            det.source_id = "mock_camera"
            det.class_id = 0
            det.class_name = "tank"
            det.confidence = 0.95
            
            # Normalize to [0, 1] relative to image dimensions
            h_img, w_img = cv_img.shape[:2]
            det.bbox_center_x = cx / w_img
            det.bbox_center_y = cy / h_img
            det.bbox_width = w / w_img
            det.bbox_height = h / h_img
            
            det.has_position = False
            det.frame_id = ""
            
            detections.append(det)
            
        array_msg = DetectionArray()
        array_msg.header = msg.header
        array_msg.interface_version = 1
        array_msg.detections = detections
        self.pub.publish(array_msg)

def main():
    rclpy.init()
    node = MockDetector()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
