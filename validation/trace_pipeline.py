#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from messages.msg import DetectionArray, TrackedTargetArray
from rosgraph_msgs.msg import Clock
import hashlib
import time

class PipelineTracer(Node):
    def __init__(self):
        super().__init__('pipeline_tracer')
        
        self.clock_time = 0.0
        
        # Subscriptions
        self.create_subscription(Clock, '/clock', self.clock_cb, 10)
        self.create_subscription(Image, '/camera', self.camera_cb, 10)
        self.create_subscription(Image, '/camera/image', self.camera_image_cb, 10)
        self.create_subscription(DetectionArray, '/targets/detections', self.detections_cb, 10)
        self.create_subscription(TrackedTargetArray, '/targets/tracked', self.tracked_cb, 10)
        self.create_subscription(Image, '/detector/annotated_image', self.annotated_cb, 10)
        
        # Last stats
        self.stats = {
            'clock': 0.0,
            'camera': {'count': 0, 'stamp': 0.0, 'hash': ''},
            'camera_image': {'count': 0, 'stamp': 0.0, 'hash': ''},
            'detections': {'count': 0, 'stamp': 0.0, 'num_detections': 0},
            'tracked': {'count': 0, 'stamp': 0.0, 'num_tracks': 0},
            'annotated': {'count': 0, 'stamp': 0.0, 'hash': ''}
        }
        
        # Timer to print stats every second
        self.timer = self.create_timer(1.0, self.print_stats)
        self.get_logger().info("Pipeline tracer initialized.")

    def clock_cb(self, msg):
        self.clock_time = msg.clock.sec + msg.clock.nanosec * 1e-9
        self.stats['clock'] = self.clock_time

    def camera_cb(self, msg):
        data_hash = hashlib.md5(msg.data).hexdigest()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.stats['camera'] = {
            'count': self.stats['camera']['count'] + 1,
            'stamp': stamp,
            'hash': data_hash
        }

    def camera_image_cb(self, msg):
        data_hash = hashlib.md5(msg.data).hexdigest()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.stats['camera_image'] = {
            'count': self.stats['camera_image']['count'] + 1,
            'stamp': stamp,
            'hash': data_hash
        }

    def detections_cb(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.stats['detections'] = {
            'count': self.stats['detections']['count'] + 1,
            'stamp': stamp,
            'num_detections': len(msg.detections)
        }

    def tracked_cb(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.stats['tracked'] = {
            'count': self.stats['tracked']['count'] + 1,
            'stamp': stamp,
            'num_tracks': len(msg.targets)
        }

    def annotated_cb(self, msg):
        data_hash = hashlib.md5(msg.data).hexdigest()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.stats['annotated'] = {
            'count': self.stats['annotated']['count'] + 1,
            'stamp': stamp,
            'hash': data_hash
        }

    def print_stats(self):
        print(f"\n--- TIME: Sim={self.stats['clock']:.3f}s, Wall={time.time():.1f}s ---")
        for key, val in self.stats.items():
            if key == 'clock':
                continue
            print(f"  {key:15s}: count={val['count']}, stamp={val['stamp']:.3f}s, info={val.get('hash', val.get('num_detections', val.get('num_tracks', '')))}")

def main():
    rclpy.init()
    node = PipelineTracer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
