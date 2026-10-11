# Detector Design Documentation

This package manages image ingestion, preprocessing, neural network inference, and output bounding box postprocessing.

## Architecture

The `detector_node` coordinates seven distinct modular managers:

1. **ImageManager**: Subscribes to `/camera/image`, converts messages to `cv::Mat` via `cv_bridge`, and provides thread-safe access.
2. **PreprocessingManager**: Resizes and scales frames as required by the inference engine.
3. **InferenceManager**: Runs neural network inference (e.g. YOLOv11m) or projects simulated 3D targets into 2D camera coordinates when in mock mode.
4. **PostProcessingManager**: Filters by confidence, applies Non-Maximum Suppression (NMS), and groups output items.
5. **EventManager**: Dispatches detector lifecycle events to `/system/events`.
6. **LogManager**: Emits diagnostic runtime logs to `/system/log`.
7. **HealthManager**: Publishes diagnostic node health to `/health/detector` and heartbeats to `/heartbeat/detector`.

```
detector_node
│
├── ImageManager
├── PreprocessingManager
├── InferenceManager
├── PostProcessingManager
├── EventManager
├── LogManager
└── HealthManager
```

## Closed-Loop Mock Mode
To allow full pipeline testing without physical camera hardware or Gazebo simulation:
- The package includes a `camera_node` publishing frames at 30 Hz.
- The `InferenceManager` subscribes to `/telemetry/state` and projects two virtual 3D targets (one stationary, one circular-moving) onto the simulated camera frame using standard pinhole camera projection equations.
- Noise is added to bounding box coordinates and 3D centers to simulate realistic camera noise.
