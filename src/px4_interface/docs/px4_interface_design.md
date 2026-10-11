# PX4 Interface Subsystem Design

## Overview
The PX4 Interface Subsystem (`px4_interface_node`) acts as the gateway between ROS2 and the flight controller (PX4/MAVROS). It decouples the upper autonomous algorithms from the lower simulation or hardware backends.

## Architecture
```
px4_interface_node
├── CommandBridge (buffers vehicle commands, publishes Twist messages to MAVROS)
├── TelemetryBridge (publishes TelemetryState, broadcasts world -> base_link TF)
├── ModeManager (tracks arming status and flight mode)
├── ConnectionManager (tracks MAVROS connection status and heartbeats)
├── EventManager (publishes system events)
├── LogManager (system logging)
└── HealthManager (health status and heartbeats)
```

## Operation Modes
To facilitate testing in environments without running PX4 hardware or a MAVROS node, the subsystem supports a dual-mode configuration selected by the `use_mock` parameter:

### 1. Mock Simulation Mode (`use_mock: true`)
- Simulates drone kinematics by integrating commanded linear velocities ($v_x, v_y, v_z$) and yaw rate ($\omega_{yaw}$) over time.
- Emulates battery drainage.
- Periodically publishes `/telemetry/state` and broadcasts the TF transform `world` -> `base_link`.

### 2. Bridge Mode (`use_mock: false`)
- Subscribes to MAVROS topics: `/mavros/local_position/pose` (PoseStamped), `/mavros/local_position/velocity_local` (TwistStamped), and `/mavros/battery` (BatteryState).
- Packs sensor measurements into a unified `TelemetryState` message and publishes it to `/telemetry/state`.
- Periodically publishes command setpoints to `/mavros/setpoint_velocity/cmd_vel_unstamped` (Twist).
- Broadcasts the `world` -> `base_link` transform based on MAVROS pose telemetry.
