#!/usr/bin/env python3

from pathlib import Path
import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from geometry_msgs.msg import TwistStamped
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State

from messages.msg import TargetState
from messages.msg import VelocityCommand
from messages.msg import ObservationPoint
from px4_interface.msg import TelemetryState


class TelemetryLogger(Node):

    def __init__(self):
        super().__init__('telemetry_logger')

        # ---------------------------------------------------------
        # SUBSCRIPTIONS
        # ---------------------------------------------------------

        # Target state from Follow Controller / Estimator
        self.target_sub = self.create_subscription(
            TargetState,
            '/control/target_state',
            self.target_callback,
            10
        )

        # Observation setpoint from Follow Controller
        self.obs_sub = self.create_subscription(
            ObservationPoint,
            '/control/observation_point',
            self.observation_callback,
            10
        )

        # Follow command from Follow Controller (body frame)
        self.follow_cmd_sub = self.create_subscription(
            VelocityCommand,
            '/control/follow_command',
            self.follow_command_callback,
            10
        )

        # Navigation command to PX4 Interface (body frame)
        self.vehicle_cmd_sub = self.create_subscription(
            VelocityCommand,
            '/vehicle/command',
            self.vehicle_command_callback,
            10
        )

        # Setpoint velocity sent to MAVROS (world/local ENU frame)
        self.mavros_cmd_sub = self.create_subscription(
            Twist,
            '/mavros/setpoint_velocity/cmd_vel_unstamped',
            self.mavros_command_callback,
            10
        )

        # Drone pose feedback
        self.pose_sub = self.create_subscription(
            PoseStamped,
            '/mavros/local_position/pose',
            self.pose_callback,
            10
        )

        # Drone velocity feedback (world ENU)
        self.velocity_sub = self.create_subscription(
            TwistStamped,
            '/mavros/local_position/velocity_local',
            self.velocity_callback,
            10
        )

        # FCU state
        self.state_sub = self.create_subscription(
            State,
            '/mavros/state',
            self.state_callback,
            10
        )

        # PX4 Interface Telemetry
        self.telemetry_sub = self.create_subscription(
            TelemetryState,
            '/telemetry/state',
            self.telemetry_callback,
            10
        )

        # ---------------------------------------------------------
        # INTERNAL STATE
        # ---------------------------------------------------------

        self.target = None
        self.observation = None
        self.follow_cmd = None
        self.vehicle_cmd = None
        self.mavros_cmd = None
        self.pose = None
        self.velocity = None
        self.fcu_state = None
        self.telemetry_state = None

        # ---------------------------------------------------------
        # FILE LOGGING (Line-buffered / Immediate Flush)
        # ---------------------------------------------------------

        self.log_dir = Path.home() / 'tank_ai_ws' / 'logs'
        self.log_dir.mkdir(parents=True, exist_ok=True)

        self.log_file = self.log_dir / 'uav_telemetry.txt'
        self.log_handle = open(
            self.log_file,
            'a',
            buffering=1
        )

        self.get_logger().info(f'Telemetry log configured: {self.log_file}')

        # ---------------------------------------------------------
        # TELEMETRY REPORT RATE (1.0 Hz)
        # ---------------------------------------------------------

        self.timer = self.create_timer(1.0, self.print_telemetry)
        self.get_logger().info('UAV control telemetry logger started successfully')

    # -------------------------------------------------------------
    # CALLBACKS
    # -------------------------------------------------------------

    def target_callback(self, msg):
        self.target = msg

    def observation_callback(self, msg):
        self.observation = msg

    def follow_command_callback(self, msg):
        self.follow_cmd = msg

    def vehicle_command_callback(self, msg):
        self.vehicle_cmd = msg

    def mavros_command_callback(self, msg):
        self.mavros_cmd = msg

    def pose_callback(self, msg):
        self.pose = msg

    def velocity_callback(self, msg):
        self.velocity = msg

    def state_callback(self, msg):
        self.fcu_state = msg

    def telemetry_callback(self, msg):
        self.telemetry_state = msg

    # -------------------------------------------------------------
    # TELEMETRY PRINTER & LOGGER
    # -------------------------------------------------------------

    def print_telemetry(self):
        lines = []

        now_msg = self.get_clock().now().to_msg()
        timestamp_text = f'{now_msg.sec}.{now_msg.nanosec:09d}'

        lines.append('=' * 76)
        lines.append(f'Timestamp: {timestamp_text} | UAV SYSTEM TELEMETRY')
        lines.append('=' * 76)

        # 1. TARGET
        lines.append('[TARGET STATE]')
        if self.target is None:
            lines.append('  Status: No target state received yet')
        else:
            p = self.target.position
            v = self.target.velocity
            t_speed = math.sqrt(v.x**2 + v.y**2 + v.z**2)
            track_state_map = {0: 'UNKNOWN', 1: 'TRACKING', 2: 'COASTING', 3: 'LOST'}
            t_state = track_state_map.get(self.target.track_state, f'CODE_{self.target.track_state}')
            lines.append(f'  Target ID   : {self.target.target_id} | Status: {t_state} | Conf: {self.target.confidence:.2f}')
            lines.append(f'  Position    : X={p.x:7.2f} m, Y={p.y:7.2f} m, Z={p.z:7.2f} m')
            lines.append(f'  Velocity    : VX={v.x:6.2f} m/s, VY={v.y:6.2f} m/s, VZ={v.z:6.2f} m/s (Speed: {t_speed:.2f} m/s)')

        # 2. FOLLOW CONTROLLER
        lines.append('')
        lines.append('[FOLLOW CONTROLLER (/control/follow_command & /control/observation_point)]')
        if self.observation is not None:
            obs_p = self.observation.desired_observation_position
            lines.append(f'  Desired Obs : X={obs_p.x:7.2f} m, Y={obs_p.y:7.2f} m, Z={obs_p.z:7.2f} m | Standoff={self.observation.desired_standoff_distance:.1f} m')
            lines.append(f'  Obs Bearing : {math.degrees(self.observation.desired_bearing_rad):6.1f}° | View Angle={self.observation.desired_view_angle_deg:.1f}°')
        if self.follow_cmd is not None:
            fc = self.follow_cmd
            lines.append(f'  Follow Cmd  : VX={fc.linear_x:6.3f}, VY={fc.linear_y:6.3f}, VZ={fc.linear_z:6.3f} m/s | WZ={fc.angular_yaw:6.3f} rad/s')
        else:
            lines.append('  Follow Cmd  : None received')

        # 3. NAVIGATION CONTROLLER
        lines.append('')
        lines.append('[NAVIGATION CONTROLLER (/vehicle/command)]')
        current_distance = -1.0
        drone_pos = None
        if self.pose is not None:
            drone_pos = self.pose.pose.position
        elif self.telemetry_state is not None:
            drone_pos = self.telemetry_state.position

        if drone_pos is not None and self.target is not None:
            dx = drone_pos.x - self.target.position.x
            dy = drone_pos.y - self.target.position.y
            current_distance = math.sqrt(dx**2 + dy**2)

        desired_dist = 15.0
        min_dist = 10.0
        safety_status = "NORMAL"
        if current_distance > 0:
            if current_distance <= min_dist:
                safety_status = "CRITICAL: MINIMUM DISTANCE BREACH (HARD RETREAT ACTIVE)"
            elif current_distance < desired_dist:
                safety_status = "BUFFER: RETREATING / HOLDING TO DESIRED STANDOFF"
            else:
                safety_status = "NORMAL TRACKING RANGE"

        lines.append(f'  Target Dist : {current_distance:6.2f} m | Desired: {desired_dist:.1f} m | Min Safety: {min_dist:.1f} m')
        lines.append(f'  Safety State: {safety_status}')
        if self.vehicle_cmd is not None:
            vc = self.vehicle_cmd
            lines.append(f'  Vehicle Cmd : VX={vc.linear_x:6.3f}, VY={vc.linear_y:6.3f}, VZ={vc.linear_z:6.3f} m/s | WZ={vc.angular_yaw:6.3f} rad/s')
        else:
            lines.append('  Vehicle Cmd : None received')

        # 4. PX4 INTERFACE
        lines.append('')
        lines.append('[PX4 INTERFACE (/mavros/setpoint_velocity/cmd_vel_unstamped)]')
        if self.mavros_cmd is not None:
            mc = self.mavros_cmd.linear
            mw = self.mavros_cmd.angular
            lines.append(f'  Setpoint ENU: VX={mc.x:6.3f}, VY={mc.y:6.3f}, VZ={mc.z:6.3f} m/s | WZ={mw.z:6.3f} rad/s')
        else:
            lines.append('  Setpoint ENU: None published yet')

        # 5. DRONE ACTUAL FEEDBACK
        lines.append('')
        lines.append('[DRONE ACTUAL FEEDBACK]')
        if drone_pos is not None:
            lines.append(f'  Position    : X={drone_pos.x:7.2f} m, Y={drone_pos.y:7.2f} m, Z={drone_pos.z:7.2f} m (Alt: {drone_pos.z:.2f} m)')
        else:
            lines.append('  Position    : Feedback not available')

        actual_vel = None
        if self.velocity is not None:
            actual_vel = self.velocity.twist.linear
            lines.append(f'  Velocity    : VX={actual_vel.x:6.3f}, VY={actual_vel.y:6.3f}, VZ={actual_vel.z:6.3f} m/s')
        elif self.telemetry_state is not None:
            actual_vel = self.telemetry_state.velocity
            lines.append(f'  Velocity    : VX={actual_vel.x:6.3f}, VY={actual_vel.y:6.3f}, VZ={actual_vel.z:6.3f} m/s (via TelemetryState)')
        else:
            lines.append('  Velocity    : Feedback not available')

        if self.fcu_state is not None:
            lines.append(f'  FCU Status  : Connected={self.fcu_state.connected}, Armed={self.fcu_state.armed}, Mode={self.fcu_state.mode}')

        # 6. COMMAND VS ACTUAL VELOCITY COMPARISON
        lines.append('')
        lines.append('[COMMAND VS ACTUAL VELOCITY FEEDBACK]')
        if self.mavros_cmd is not None and actual_vel is not None:
            cmd = self.mavros_cmd.linear
            err_vx = cmd.x - actual_vel.x
            err_vy = cmd.y - actual_vel.y
            err_vz = cmd.z - actual_vel.z
            err_speed = math.sqrt(err_vx**2 + err_vy**2 + err_vz**2)
            lines.append(f'  VX (ENU) : cmd={cmd.x:6.3f} m/s, act={actual_vel.x:6.3f} m/s, err={err_vx:6.3f} m/s')
            lines.append(f'  VY (ENU) : cmd={cmd.y:6.3f} m/s, act={actual_vel.y:6.3f} m/s, err={err_vy:6.3f} m/s')
            lines.append(f'  VZ (ENU) : cmd={cmd.z:6.3f} m/s, act={actual_vel.z:6.3f} m/s, err={err_vz:6.3f} m/s')
            lines.append(f'  Total 3D Velocity Tracking Error: {err_speed:6.3f} m/s')
        else:
            lines.append('  Velocity comparison waiting for synchronized command and actual feedback')

        lines.append('=' * 76)

        report = '\n'.join(lines)
        print(report, flush=True)

        try:
            self.log_handle.write(report + '\n')
            self.log_handle.flush()
        except Exception as e:
            self.get_logger().error(f'Failed to write telemetry to file: {e}')

    def close_log(self):
        if self.log_handle:
            self.log_handle.flush()
            self.log_handle.close()
            self.log_handle = None


def main(args=None):
    rclpy.init(args=args)
    node = TelemetryLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_log()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
