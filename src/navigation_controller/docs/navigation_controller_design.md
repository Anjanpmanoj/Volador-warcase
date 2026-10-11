# Navigation Controller Subsystem Design

## Overview
The Navigation Controller Subsystem (`navigation_controller_node`) acts as the command arbiter and safety limiter for the UAV. It is the sole publisher of final vehicle commands to `/vehicle/command`.

## Architecture
```
navigation_controller_node
├── ArbitrationManager (selects active cmd, translates position-based SearchCommand)
├── PriorityManager (monitors active command timeouts)
├── SafetyManager (validates inputs for NaN/infinity values)
├── CommandLimiter (applies max speed, max yaw rate, and acceleration limits)
├── EventManager (publishes system events)
├── LogManager (system logging)
└── HealthManager (health status and heartbeats)
```

## Arbitration & Limit Logic
1. Runs a periodic control loop at 20 Hz.
2. Reads the current mission state.
3. Selects the corresponding input command source:
   - `PATROL` / `RETURN_TO_PATROL` state -> `/patrol/command` (VelocityCommand)
   - `FOLLOW` state -> `/control/follow_command` (VelocityCommand)
   - `SEARCH` state -> `/control/search_command` (SearchCommand)
4. For `SEARCH`, the `ArbitrationManager` translates the position setpoint into a body-frame velocity using a proportional controller:
   - Local position errors are transformed from the `world` to `base_link` using TF.
   - Velocities are commanded proportional to relative X, Y, Z offsets.
   - Yaw rate is commanded to turn the drone towards the target position.
5. If the active command source times out or TF is unavailable, a safe zero-velocity command is generated.
6. The `SafetyManager` filters out invalid values (NaN, infinity).
7. The `CommandLimiter` restricts:
   - Velocity magnitude to `max_velocity`.
   - Yaw rate to `max_yaw_rate`.
   - Acceleration magnitude to `max_acceleration` (by comparison with the previously sent command).
8. The final commanded velocity is published to `/vehicle/command`.
