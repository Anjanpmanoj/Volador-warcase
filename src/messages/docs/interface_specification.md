# Interface Specification

## Overview

This document defines the communication contracts for the Stage 1 autonomous UAV target detection and tracking system.

The purpose of these interfaces is to allow independent development of all subsystems while maintaining compatibility through stable ROS2 contracts.

---

# Message Interfaces

## Detection.msg

### Purpose

Represents a single detector-independent object observation.

### Published By

* detector_node

### Consumed By

* tracker_node

### Units

| Field       | Unit   |
| ----------- | ------ |
| bbox_*      | pixels |
| confidence  | 0-1    |
| position_3d | meters |

### Coordinate Frame

camera_link

### Timestamp

header.stamp

### Expected Usage

Represents one object detection produced by any detector.

---

## DetectionArray.msg

### Purpose

Collection of detections.

### Published By

* detector_node

### Consumed By

* tracker_node

### Expected Usage

Transfers all detections from one frame.

---

## TrackedTarget.msg

### Purpose

Represents a persistent target.

### Published By

* tracker_node

### Consumed By

* mission_manager_node
* follow_controller_node
* search_node

### Units

| Field       | Unit    |
| ----------- | ------- |
| position    | meters  |
| velocity    | m/s     |
| confidence  | 0-1     |
| age_seconds | seconds |

### Coordinate Frame

world

### Timestamp

header.stamp

### Expected Usage

Stores target state independently of detector implementation.

---

## MissionState.msg

### Purpose

Represents the current mission state.

### Published By

* mission_manager_node

### Consumed By

* all nodes

### Expected Usage

Provides the current state machine status.

---

## SearchCommand.msg

### Purpose

Provides information needed for target reacquisition.

### Published By

* mission_manager_node

### Consumed By

* search_node

### Units

| Field           | Unit    |
| --------------- | ------- |
| position        | meters  |
| velocity        | m/s     |
| search_radius   | meters  |
| timeout_seconds | seconds |

---

## VelocityCommand.msg

### Purpose

Represents vehicle motion commands.

### Published By

* follow_controller_node
* search_node

### Consumed By

* flight_controller_adapter_node

### Units

| Field     | Unit  |
| --------- | ----- |
| linear_*  | m/s   |
| angular_* | rad/s |

### Coordinate Frame

base_link

---

# Service Interfaces

## SelectTarget.srv

### Server

mission_manager_node

### Clients

operator_interface_node

### Purpose

Select a target for tracking and following.

---

## ResetTracker.srv

### Server

tracker_node

### Purpose

Reset tracker state.

---

## ResumePatrol.srv

### Server

mission_manager_node

### Purpose

Return the system to patrol mode.

---

## CancelSearch.srv

### Server

search_node

### Purpose

Terminate an active search operation.

---

# Action Interfaces

## FollowTarget.action

### Client

mission_manager_node

### Server

follow_controller_node

### Purpose

Long-running target following operation.

---

## SearchTarget.action

### Client

mission_manager_node

### Server

search_node

### Purpose

Long-running target search operation.

---

# Enumerations

## Mission States

PATROL

DETECT

TRACK

FOLLOW

TARGET_LOST

SEARCH

REACQUIRE

RETURN_TO_PATROL

STRIKE

BATTLE_DAMAGE_ASSESSMENT

RETURN_HOME

FAILSAFE

---

## Event Types

TARGET_DETECTED

TRACK_CREATED

TARGET_SELECTED

TARGET_LOST

SEARCH_STARTED

TARGET_REACQUIRED

SEARCH_ABORTED

PATROL_RESUMED

---

## Log Severities

DEBUG

INFO

WARN

ERROR

FATAL

---

## Target Classes

TANK

APC

IFV

TRUCK

ARTILLERY

DESTROYED_VEHICLE

---

# Versioning Policy

Every custom interface contains:

* std_msgs/Header header
* uint32 interface_version

Rules:

* Never remove fields.
* Never change units.
* Never renumber enumerations.
* Only append new fields.

---

# Timestamp Policy

All synchronized interfaces use:

* header.stamp
* builtin_interfaces/Time

Time source:

* ROS clock

Node-local clocks are prohibited.

---

# Namespace Policy

Interfaces shall support:

* /uav1/*
* /uav2/*
* /uav3/*

No interface shall contain hardcoded UAV names.

---

# Design Principles

Interfaces must be:

* Algorithm independent.
* Detector independent.
* Multi-UAV compatible.
* Versioned.
* Future extensible.

Interfaces must never contain:

* YOLO-specific fields.
* ByteTrack-specific fields.
* Kalman filter states.
* PID controller variables.
* MPC controller variables.
