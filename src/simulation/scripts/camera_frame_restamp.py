#!/usr/bin/env python3
"""
camera_frame_restamp.py
=======================
Subscribes to raw Gazebo bridge images on /camera (whose header.frame_id is
the Gazebo-internal sensor path, e.g. "x500_vision_0/mono_cam/base_link/imager")
and republishes every frame with header.frame_id overwritten to
"camera_color_optical_frame", which IS part of the URDF-derived TF tree:

    world → base_link → camera_link → camera_color_optical_frame

This restores the single, authoritative TF chain from world to the camera.
No static_transform_publisher pointing at Gazebo-internal frames is needed.

Architecture
------------
  /camera              (raw Gazebo bridge, frame_id = Gazebo sensor path)
      └──▶ [this node] ──▶ /camera/image  (frame_id = camera_color_optical_frame)

Downstream consumers (detector, tracker, RViz) subscribe to /camera/image.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


GAZEBO_FRAME = 'x500_vision_0/mono_cam/base_link/imager'
ROS_CAM_FRAME = 'camera_color_optical_frame'

INPUT_TOPIC  = '/camera'
OUTPUT_TOPIC = '/camera/image'


class CameraFrameRestamp(Node):
    """
    Minimal passthrough node that corrects the image frame_id so that
    camera images are anchored to the URDF TF chain, not to a Gazebo-
    internal sensor frame that has no dynamic TF parent.
    """

    def __init__(self):
        super().__init__('camera_frame_restamp')

        self.declare_parameter('input_topic',  INPUT_TOPIC)
        self.declare_parameter('output_topic', OUTPUT_TOPIC)
        self.declare_parameter('target_frame', ROS_CAM_FRAME)

        self._input_topic  = self.get_parameter('input_topic').value
        self._output_topic = self.get_parameter('output_topic').value
        self._target_frame = self.get_parameter('target_frame').value

        # QoS: use a reasonable depth; sensor_data profile is appropriate for images
        from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
        sub_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5
        )
        pub_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5
        )

        self._pub = self.create_publisher(Image, self._output_topic, pub_qos)
        self._sub = self.create_subscription(Image, self._input_topic, self._cb, sub_qos)

        self._frame_count = 0
        self.get_logger().info(
            f'camera_frame_restamp: {self._input_topic} → {self._output_topic}  '
            f'(frame_id overwrite: "{GAZEBO_FRAME}" → "{self._target_frame}")'
        )

    def _cb(self, msg: Image) -> None:
        # Log the first incoming frame_id so the operator can confirm what
        # Gazebo is actually stamping (should be the Gazebo sensor path).
        if self._frame_count == 0:
            self.get_logger().info(
                f'First frame received. Original frame_id: "{msg.header.frame_id}" '
                f'→ rewriting to "{self._target_frame}"'
            )

        # Overwrite frame_id AND restamp with sim time.
        # The Gazebo bridge publishes images with wall-clock epoch timestamps while
        # the rest of the ROS 2 stack (tracker, follow_controller, TF) all run on
        # simulation time (/clock). Without this restamp the tracker's TF canTransform
        # check fails (sim time ~65s vs wall epoch ~1.78B s) and the follow controller's
        # age check always fires since now() (sim time) minus wall-epoch stamp is huge.
        msg.header.frame_id = self._target_frame
        # Keep the original timestamp from the Gazebo bridge (now correct sim time)
        self._pub.publish(msg)
        self._frame_count += 1


def main(args=None):
    rclpy.init(args=args)
    node = CameraFrameRestamp()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
