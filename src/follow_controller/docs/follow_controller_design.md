# Follow Controller Subsystem Design

## Overview
The Follow Controller Subsystem (`follow_controller_node`) implements target-following behavior. It maintains top-down geometry, stable observation, and target centering by publishing velocity setpoints.

## Architecture
```
follow_controller_node
├── GeometryManager (uses TF to transform world coords to base_link)
├── TargetCenteringManager (calculates centering and altitude errors)
├── VelocityController (PID loop for body-frame translation velocities)
├── YawController (PID loop for heading alignment to face target)
├── EventManager (publishes system events, e.g. TARGET_LOST)
├── LogManager (system logging)
└── HealthManager (health status and heartbeats)
```

## Control Flow
1. Once active via `FollowTarget.action` from the Mission Manager, the execution thread runs at 10 Hz.
2. It fetches the target's world position from `/targets/history`.
3. If target tracking is lost or updates cease, the node publishes `TARGET_LOST` event (Event ID 3) and fails the action.
4. If target is active, `GeometryManager` looks up the `world` -> `base_link` transform from the TF tree and transforms the target position into the drone's body frame.
5. `TargetCenteringManager` computes horizontal offsets ($e_x$, $e_y$), altitude tracking error ($e_z$), current distance, and Euclidean centering error.
6. The `VelocityController` and `YawController` evaluate the PID loops to calculate command velocities ($v_x, v_y, v_z$) and yaw rate ($\omega_{yaw}$), which are limited to safety parameters and published to `/control/follow_command` (VelocityCommand).
