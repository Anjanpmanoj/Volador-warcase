#!/usr/bin/env python3

import os
import sys
import math
import csv
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from px4_interface.msg import TelemetryState
from messages.msg import MissionState, SelectedTarget, TrackedTargetArray, VelocityCommand
from cv_bridge import CvBridge
import cv2
import numpy as np

# Try importing matplotlib for plotting on exit
try:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    HAS_MATPLOTLIB = True
except ImportError:
    HAS_MATPLOTLIB = False

class DebugVisualOverlay(Node):
    def __init__(self):
        super().__init__('debug_visual_overlay')
        self.get_logger().info("Initializing Debug Visual Overlay Node...")
        
        self.bridge = CvBridge()
        
        # State variables
        self.telemetry = None
        self.mission_state = None
        self.selected_target = None
        self.tracked_targets = None
        self.follow_command = None
        self.vehicle_command = None
        
        # Logs list for writing to CSV
        self.log_data = []
        self.start_time = time.time()
        self.csv_path = '/home/adhithyan/tank_ai_ws/validation/debug_logs.csv'
        self.plot_path = '/home/adhithyan/tank_ai_ws/validation/yaw_tracking_plot.png'
        
        # Subscriptions
        self.image_sub = self.create_subscription(
            Image, '/detector/annotated_image', self.image_cb, 10)
        self.telemetry_sub = self.create_subscription(
            TelemetryState, '/telemetry/state', self.telemetry_cb, 10)
        self.mission_state_sub = self.create_subscription(
            MissionState, '/mission/state', self.mission_state_cb, 10)
        self.selected_target_sub = self.create_subscription(
            SelectedTarget, '/mission/selected_target', self.selected_target_cb, 10)
        self.tracked_targets_sub = self.create_subscription(
            TrackedTargetArray, '/targets/tracked', self.tracked_targets_cb, 10)
        self.follow_cmd_sub = self.create_subscription(
            VelocityCommand, '/control/follow_command', self.follow_cmd_cb, 10)
        self.vehicle_cmd_sub = self.create_subscription(
            VelocityCommand, '/vehicle/command', self.vehicle_cmd_cb, 10)
            
        # Publisher
        self.image_pub = self.create_publisher(
            Image, '/detector/annotated_image_debug', 10)
            
        # Initialize CSV file
        with open(self.csv_path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([
                'Timestamp', 'TimeElapsed', 'State', 'TargetID', 
                'UAV_X', 'UAV_Y', 'UAV_Z', 'UAV_Yaw',
                'Target_X', 'Target_Y', 'Target_Z',
                'DesiredYaw', 'YawError',
                'TargetPixelX', 'TargetPixelY',
                'PixelErrorX', 'PixelErrorY',
                'TranslationScale',
                'Follow_VX', 'Follow_VY', 'Follow_VZ', 'Follow_YawRate',
                'PX4_VX', 'PX4_VY', 'PX4_VZ', 'PX4_YawRate'
            ])

        self.get_logger().info(f"Logging data to {self.csv_path}")

    def telemetry_cb(self, msg):
        self.telemetry = msg

    def mission_state_cb(self, msg):
        self.mission_state = msg

    def selected_target_cb(self, msg):
        self.selected_target = msg

    def tracked_targets_cb(self, msg):
        self.tracked_targets = msg

    def follow_cmd_cb(self, msg):
        self.follow_command = msg

    def vehicle_cmd_cb(self, msg):
        self.vehicle_command = msg

    def image_cb(self, msg):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"cv_bridge conversion failed: {str(e)}")
            return
            
        h, w, _ = cv_img.shape
        img_cx, img_cy = w // 2, h // 2
        
        # Default/Fallback values
        state_str = "UNKNOWN"
        target_id = 0
        uav_pos = [0.0, 0.0, 0.0]
        uav_yaw = 0.0
        target_pos = [0.0, 0.0, 0.0]
        des_yaw = 0.0
        yaw_err = 0.0
        target_pixel = [0.5, 0.5]
        pixel_err = [0.0, 0.0]
        trans_scale = 1.0
        
        # Populate Mission State
        if self.mission_state:
            state_map = {0: "IDLE/PATROL", 2: "TRACK", 5: "SEARCH"}
            state_str = state_map.get(self.mission_state.current_state, f"STATE_{self.mission_state.current_state}")
            
        # Populate Telemetry
        if self.telemetry:
            uav_pos = [self.telemetry.position.x, self.telemetry.position.y, self.telemetry.position.z]
            uav_yaw = self.telemetry.heading
            
        # Populate Target Details & Pixel Errors
        target_found = False
        if self.selected_target and self.selected_target.valid and self.tracked_targets:
            target_id = self.selected_target.target_id
            for target in self.tracked_targets.targets:
                if target.target_id == target_id:
                    target_pos = [target.position.x, target.position.y, target.position.z]
                    target_pixel = [target.bbox_center_x, target.bbox_center_y]
                    pixel_err = [(target.bbox_center_x - 0.5) * w, (target.bbox_center_y - 0.5) * h]
                    target_found = True
                    break
                    
        # Compute Desired Yaw and Yaw Error
        if target_found:
            dx = target_pos[0] - uav_pos[0]
            dy = target_pos[1] - uav_pos[1]
            des_yaw = math.atan2(dy, dx)
            yaw_err = des_yaw - uav_yaw
            # Normalize to [-pi, pi]
            while yaw_err > math.pi: yaw_err -= 2.0 * math.pi
            while yaw_err < -math.pi: yaw_err += 2.0 * math.pi
            
            # Compute Translation Scale (Visibility Factor)
            dist_from_center_x = abs(target_pixel[0] - 0.5) * 2.0
            dist_from_center_y = abs(target_pixel[1] - 0.5) * 2.0
            max_norm_dist = max(dist_from_center_x, dist_from_center_y)
            if max_norm_dist > 0.70:
                trans_scale = max(0.0, 1.0 - (max_norm_dist - 0.70) / (0.95 - 0.70))
        
        # Populate Commands
        f_vx, f_vy, f_vz, f_wz = 0.0, 0.0, 0.0, 0.0
        if self.follow_command:
            f_vx = self.follow_command.linear_x
            f_vy = self.follow_command.linear_y
            f_vz = self.follow_command.linear_z
            f_wz = self.follow_command.angular_yaw
            
        p_vx, p_vy, p_vz, p_wz = 0.0, 0.0, 0.0, 0.0
        if self.vehicle_command:
            p_vx = self.vehicle_command.linear_x
            p_vy = self.vehicle_command.linear_y
            p_vz = self.vehicle_command.linear_z
            p_wz = self.vehicle_command.angular_yaw
            
        # Log to list for CSV
        elapsed = time.time() - self.start_time
        row = [
            time.time(), elapsed, state_str, target_id,
            uav_pos[0], uav_pos[1], uav_pos[2], uav_yaw,
            target_pos[0], target_pos[1], target_pos[2],
            des_yaw, yaw_err,
            target_pixel[0], target_pixel[1],
            pixel_err[0], pixel_err[1],
            trans_scale,
            f_vx, f_vy, f_vz, f_wz,
            p_vx, p_vy, p_vz, p_wz
        ]
        self.log_data.append(row)
        
        # Write to CSV
        with open(self.csv_path, 'a', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(row)
            
        # DRAW VISUAL OVERLAYS
        # 1. Bounding box center & Image Center lines
        cv2.line(cv_img, (img_cx - 10, img_cy), (img_cx + 10, img_cy), (255, 255, 255), 1)
        cv2.line(cv_img, (img_cx, img_cy - 10), (img_cx, img_cy + 10), (255, 255, 255), 1)
        
        if target_found:
            tx_pixel = int(target_pixel[0] * w)
            ty_pixel = int(target_pixel[1] * h)
            # Target center circle
            cv2.circle(cv_img, (tx_pixel, ty_pixel), 6, (0, 0, 255), 2)
            # Line from image center to target center
            cv2.line(cv_img, (img_cx, img_cy), (tx_pixel, ty_pixel), (0, 255, 255), 2)
            
        # 2. Text overlay panel (HUD)
        hud_color = (0, 255, 0) if trans_scale > 0.5 else (0, 255, 255)
        if trans_scale == 0.0:
            hud_color = (0, 0, 255)
            
        # Draw transparent HUD background box
        cv2.rectangle(cv_img, (10, 10), (320, 220), (0, 0, 0), -1)
        # Add border
        cv2.rectangle(cv_img, (10, 10), (320, 220), hud_color, 1)
        
        font = cv2.FONT_HERSHEY_SIMPLEX
        scale = 0.45
        thickness = 1
        
        cv2.putText(cv_img, f"STATE: {state_str}", (20, 30), font, scale, hud_color, thickness)
        cv2.putText(cv_img, f"LOCKED TARGET: ID {target_id}", (20, 50), font, scale, hud_color, thickness)
        cv2.putText(cv_img, f"UAV YAW (ACT): {math.degrees(uav_yaw):.2f} deg", (20, 70), font, scale, hud_color, thickness)
        cv2.putText(cv_img, f"DESIRED YAW  : {math.degrees(des_yaw):.2f} deg", (20, 90), font, scale, hud_color, thickness)
        cv2.putText(cv_img, f"YAW ERROR    : {math.degrees(yaw_err):.2f} deg", (20, 110), font, scale, hud_color, thickness)
        cv2.putText(cv_img, f"PIXEL ERR X/Y: [{pixel_err[0]:.1f}, {pixel_err[1]:.1f}]", (20, 130), font, scale, hud_color, thickness)
        cv2.putText(cv_img, f"TRANS SCALE  : {trans_scale:.3f}", (20, 150), font, scale, hud_color, thickness)
        cv2.putText(cv_img, f"CMD YAW RATE : {p_wz:.3f} rad/s", (20, 170), font, scale, hud_color, thickness)
        cv2.putText(cv_img, f"CMD VX/VY/VZ : [{p_vx:.2f}, {p_vy:.2f}, {p_vz:.2f}] m/s", (20, 190), font, scale, hud_color, thickness)
        cv2.putText(cv_img, f"UAV Z (ALT)  : {uav_pos[2]:.2f} m", (20, 210), font, scale, hud_color, thickness)
        
        # Publish annotated debug image
        try:
            debug_msg = self.bridge.cv2_to_imgmsg(cv_img, encoding='bgr8')
            debug_msg.header = msg.header
            self.image_pub.publish(debug_msg)
        except Exception as e:
            self.get_logger().error(f"Failed to publish debug image: {str(e)}")

    def save_plots(self):
        if not HAS_MATPLOTLIB:
            self.get_logger().warn("matplotlib not available. Cannot generate plot.")
            return
            
        if not self.log_data:
            self.get_logger().warn("No data logged. Cannot generate plot.")
            return
            
        data = np.array(self.log_data, dtype=object)
        elapsed = data[:, 1].astype(float)
        act_yaw = np.degrees(data[:, 7].astype(float))
        des_yaw = np.degrees(data[:, 11].astype(float))
        yaw_err = np.degrees(data[:, 12].astype(float))
        
        # Check if we were actively tracking a target (when TargetID > 0)
        target_ids = data[:, 3].astype(int)
        tracking_mask = target_ids > 0
        
        if not np.any(tracking_mask):
            self.get_logger().info("No tracking phases recorded. Generating full plot.")
            plot_mask = np.ones_like(elapsed, dtype=bool)
        else:
            plot_mask = tracking_mask
            
        plt.figure(figsize=(10, 8))
        
        # Subplot 1: Desired vs Actual Yaw
        plt.subplot(2, 1, 1)
        plt.plot(elapsed[plot_mask], des_yaw[plot_mask], 'r--', label='Desired Yaw (Heading to Target)')
        plt.plot(elapsed[plot_mask], act_yaw[plot_mask], 'b-', label='Actual UAV Yaw')
        plt.title('UAV Heading (Yaw) Tracking Over Time')
        plt.xlabel('Time (s)')
        plt.ylabel('Heading (deg)')
        plt.grid(True)
        plt.legend()
        
        # Subplot 2: Yaw Error
        plt.subplot(2, 1, 2)
        plt.plot(elapsed[plot_mask], yaw_err[plot_mask], 'g-', label='Yaw Error')
        plt.xlabel('Time (s)')
        plt.ylabel('Yaw Error (deg)')
        plt.grid(True)
        plt.legend()
        
        plt.tight_layout()
        plt.savefig(self.plot_path)
        plt.close()
        self.get_logger().info(f"Yaw tracking plot saved to {self.plot_path}")

def main(args=None):
    rclpy.init(args=args)
    node = DebugVisualOverlay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("KeyboardInterrupt received.")
    finally:
        node.save_plots()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
