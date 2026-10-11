# Operator Interface Subsystem Design

---

# Purpose

The Operator Interface subsystem provides the human-machine interface between the operator and the mission subsystem.

The operator remains the highest authority in the architecture.

This subsystem allows the operator to:

* Observe targets.
* Select one target.
* Cancel search.
* Resume patrol.
* Monitor system status.

The subsystem performs no autonomous decisions.

---

# Responsibilities

The subsystem is responsible for:

* Displaying target information.
* Maintaining operator target selection.
* Issuing operator commands.
* Publishing events.
* Publishing logs.
* Publishing health information.
* Publishing heartbeats.

The subsystem is not responsible for:

* Detection.
* Tracking.
* Search algorithms.
* Target prioritization.
* Vehicle control.
* PX4 integration.

---

# Internal Architecture

operator_interface_node

* TargetDisplayManager
* SelectionManager
* CommandManager
* EventManager
* LogManager
* HealthManager

---

# Inputs

## /targets/history

Message:

TargetHistory.msg

Purpose:

Receive target histories from the Target Database subsystem.

---

## /mission/state

Message:

MissionState.msg

Purpose:

Observe current mission state.

---

## /system/events

Message:

SystemEvent.msg

Purpose:

Observe system events.

---

# Outputs

## /operator/selected_target

Message:

SelectedTarget.msg

Purpose:

Publish operator-selected target.

---

## /system/events

Message:

SystemEvent.msg

Purpose:

Publish operator-generated events.

---

## /system/log

Message:

SystemLog.msg

Purpose:

Publish logs.

---

## /health/operator_interface

Message:

HealthStatus.msg

Purpose:

Publish node health information.

---

## /heartbeat/operator_interface

Message:

Heartbeat.msg

Purpose:

Publish periodic heartbeat.

---

# Service Clients

The subsystem uses:

* SelectTarget.srv
* CancelSearch.srv
* ResumePatrol.srv

Service ownership remains with the Mission subsystem.

---

# Authority Hierarchy

Operator

↓

Operator Interface

↓

Mission Manager

↓

Autonomous Subsystems

Human authority always overrides autonomy.

---

# Failure Modes

## Target Database unavailable

No targets are displayed.

---

## Mission subsystem unavailable

Operator commands fail.

---

## Operator interface failure

Autonomous subsystems continue operating.

---

# Event Generation

Examples:

* TARGET_SELECTED
* SEARCH_ABORTED
* PATROL_RESUME_REQUESTED

---

# Future Expandability

The architecture supports future integration of:

* EO cameras.
* IR cameras.
* Tactical overlays.
* Map displays.
* Multiple operators.
* Multi-UAV control.

No redesign should be required.

---

# Phase 3 Completion Criteria

✓ Operator observes targets.

✓ Operator selects one target.

✓ Operator issues commands.

✓ Event publication exists.

✓ Logging support exists.

✓ Health publication exists.

✓ Heartbeat publication exists.

✓ Human authority is preserved.

✓ No autonomous decisions are made.

✓ Target Database remains the source of truth.

✓ No detector implementation exists.

✓ No tracker implementation exists.

✓ No PX4 integration exists.
