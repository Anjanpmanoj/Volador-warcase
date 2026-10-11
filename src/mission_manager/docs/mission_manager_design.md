# Mission Manager Design

## Purpose

Central orchestration subsystem for Stage 1 UAV.

---

## State Machine

PATROL

DETECT

TRACK

FOLLOW

TARGET_LOST

SEARCH

REACQUIRE

RETURN_TO_PATROL

---

## Event Processing

Consumes:

/system/events

Produces:

transition requests.

---

## Transition Guards

PATROL → DETECT

DETECT → TRACK

TRACK → FOLLOW

FOLLOW → TARGET_LOST

TARGET_LOST → SEARCH

SEARCH → REACQUIRE

SEARCH → RETURN_TO_PATROL

REACQUIRE → FOLLOW

RETURN_TO_PATROL → PATROL

---

## Action Ownership

FollowTarget.action

SearchTarget.action

---

## Failure Ownership

Search timeout

Reacquisition failure

Future FAILSAFE

---

## Authority Hierarchy

Operator

↑

Mission Manager

↑

Controllers

↑

Perception