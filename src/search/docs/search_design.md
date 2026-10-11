# Search Subsystem Design

## Overview
The Search Subsystem (`search_node`) predicts target motion and drives a search pattern to reacquire a target once tracking is lost.

## Architecture
```
search_node
├── PredictionManager (constant-velocity extrapolation)
├── SearchPatternManager (generates circle, spiral, expanding square offsets)
├── ReacquisitionManager (checks if target tracking is restored)
├── TimeoutManager (tracks search duration)
├── EventManager (publishes system events)
├── LogManager (handles logging to system topic and console)
└── HealthManager (publishes status and heartbeats)
```

## Control & Output Flow
1. Upon activation via `SearchTarget.action`, a background search loop runs at 10 Hz.
2. The `PredictionManager` extrapolates the target position from `/targets/history` using the current target velocity and the prediction horizon.
3. The `SearchPatternManager` computes offset coordinates ($dx$, $dy$) depending on the selected pattern (`spiral`, `circular`, `square`) and elapsed time.
4. The node publishes the setpoint coordinates inside `/control/search_command` of type `messages::msg::SearchCommand`.
5. Downstream controllers (e.g. Navigation Controller) track these coordinates as a moving setpoint.
6. The node exits when the target is reacquired (publishes `TARGET_REACQUIRED` event) or when search times out (publishes `SEARCH_ABORTED` event).
