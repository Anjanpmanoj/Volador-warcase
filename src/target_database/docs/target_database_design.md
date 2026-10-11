# Target Database Design

## Purpose

The target_database_node provides persistent memory for tracked targets.

It acts as the single source of truth for target information and remains independent of any tracking algorithm.

---

# Responsibilities

The node maintains:

- Track ID
- Class ID
- Position history
- Velocity history
- Confidence history
- Track age
- Last update timestamp

---

# Inputs

## Topic

```text
/targets/tracked
```

Message:

```text
TrackedTargetArray.msg
```

---

# Outputs

## Target History

Topic:

```text
/targets/history
```

Message:

```text
TargetHistory.msg
```

---

## Health

Topic:

```text
/health/target_database
```

Message:

```text
HealthStatus.msg
```

---

## Events

Topic:

```text
/system/events
```

Examples:

- TRACK_CREATED
- TRACK_UPDATED
- TRACK_REMOVED

---

## Logs

Topic:

```text
/system/log
```

Used for diagnostics and replay.

---

## Heartbeat

Topic:

```text
/heartbeat/target_database
```

Message:

```text
Heartbeat.msg
```

---

# Internal Modules

## TrackManager

Responsible for:

- Creating tracks
- Updating tracks
- Removing tracks

---

## TargetStore

Responsible for:

- Persistent target records

---

## HistoryManager

Responsible for:

- Position history
- Velocity history
- Confidence history

---

## AgeManager

Responsible for:

- Track age
- Last update timestamp
- Timeout handling

---

## EventManager

Responsible for:

Publishing:

- SystemEvent.msg
- SystemLog.msg

---

## HealthManager

Responsible for:

Publishing:

- HealthStatus.msg
- Heartbeat.msg

---

# Parameter Ownership

Owned exclusively by target_database_node:

- max_history_length
- track_timeout
- confidence_decay
- cleanup_rate

No other node owns these parameters.

---

# Failure Modes

## Missing Input

Cause:

No /targets/tracked messages.

Action:

Publish health warning.

---

## Track Timeout

Cause:

Track exceeds timeout.

Action:

Generate TRACK_REMOVED event.

---

## Unbounded History Growth

Cause:

History vectors become too large.

Action:

Trim history to max_history_length.

---

## Duplicate Track IDs

Cause:

Tracker bug.

Action:

Update existing track instead of creating a new one.

---

# Design Principles

- Single source of truth.
- Tracker independent.
- Multi-target support.
- Future expandable.
- No detector assumptions.
- No controller assumptions.
- No PX4 assumptions.