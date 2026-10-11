# Tracker Design Documentation

This package implements a modular, algorithm-independent Multi-Object Tracking (MOT) subsystem.

## Architecture

The `tracker_node` orchestrates seven distinct, modular manager classes:

1. **DetectionManager**: Receives, validates, and filters incoming target detections.
2. **AssociationManager**: Associates detections with existing tracks using 2D Intersection-over-Union (IoU) or 3D Euclidean distance.
3. **VelocityEstimator**: Computes moving average velocity vectors in 3D based on target position histories.
4. **TrackManager**: Controls track lifecycle (Tentative, Confirmed, Lost, Terminated) and increments hits/misses.
5. **EventManager**: Dispatches system events (e.g. track created, confirmed, lost, reacquired) to `/system/events`.
6. **LogManager**: Emits structured logging metrics to `/system/log`.
7. **HealthManager**: Publishes diagnostic node health to `/health/tracker` and sequence heartbeats to `/heartbeat/tracker`.

```
tracker_node
│
├── DetectionManager
├── AssociationManager
├── VelocityEstimator
├── TrackManager
├── EventManager
├── LogManager
└── HealthManager
```

## Supported Algorithms

The core tracker is encapsulated behind an abstract `TrackerAlgorithm` interface. The default implementation uses a **ByteTrack** style algorithm:
- First associates high-confidence detections with active tracks using 3D spatial distance or 2D bounding boxes.
- Second associates unmatched tracks with lower confidence detections to handle occlusion.
- Spawns tentative tracks from unmatched high-confidence detections.
- Deletes tracks that remain unassociated beyond a configurable age threshold.
