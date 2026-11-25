# P4 Quantitative Verification Protocol

Status: DRAFT
Source: P4 Roadmap / P4-P5 Verification v1.1

## 1. Purpose

Verify the performance and reliability of the P4 autonomous
navigation system using reproducible experiments.

Core process:
Baseline -> Modification -> Re-test -> Comparison

## 2. Development Baseline

- Platform: P3 Warehouse Digital Twin
- Robot: Nova Carter
- ROS2: Jazzy
- Simulator: Isaac Sim
- P4 SLAM / AMCL / Nav2: Not yet implemented

## 3. Evaluation Scenarios

S1: Open-space navigation
S2: Narrow corridor navigation
S3: Static obstacle and detour
S4: Dynamic obstacle or sensor disturbance (conditional)

Scenario locations, start/goal poses, and obstacle
configurations will be defined before each formal test.

## 4. Candidate KPIs

Mapping:
- Map geometry error and coverage/quality
- Map save and reload reproducibility

Localization:
- Position RMSE
- Yaw MAE
- Initial convergence time

Navigation:
- Goal arrival success rate
- Arrival position and orientation error
- Navigation duration
- Actual traveled distance
- Collision and recovery events

Mission:
- End-to-end mission completion rate
- Failure stage and termination reason

Use only KPIs relevant to each experiment.
Unavailable measurements must be recorded as N/A.

## 5. Experiment Design

Before each comparison experiment, define:
- Hypothesis
- Modified variable
- Controlled conditions
- Measurement method
- Success and failure criteria
- Required evidence

## 6. Trial Classification

- SUCCESS: Predefined success conditions satisfied
- FAILURE: Valid trial did not satisfy success conditions
- CANCELLED: Goal or mission cancelled
- INVALID: Trial excluded under predefined rules
- UNEVALUABLE: Insufficient evidence for a valid judgment
- SAFE_STOP: Defined safe termination, not mission completion

Success rate denominator and cancellation handling
must be fixed before formal evaluation.

## 7. Measurement Rules

- Record source topic, frame, and time basis.
- Distinguish estimated pose from independent ground truth.
- Distinguish planned path length from traveled distance.
- Record unsuccessful trials and failure reasons.
- Never substitute zero for missing measurement evidence.

## 8. Pilot and Formal Evaluation

Pilot:
- Verify sensor data and logging availability.
- Check timestamp alignment and reset behavior.
- Check whether proposed KPI thresholds are measurable.

Formal evaluation:
- Freeze protocol, scenarios, and acceptance thresholds.
- Preserve both baseline and modified configurations.
- Compare under equivalent controlled conditions.
- Keep tuning and final evaluation sets separate.

Repetition counts and numerical thresholds: TBD.

## 9. Evidence Preservation

Before changing settings or repeating failed trials:
- Preserve original logs.
- Preserve configuration and execution commands.
- Record observed robot behavior.
- Record collisions, manual intervention, and goal cancellation.

## 10. Completion Status

Track separately:
- Functional completion
- Evaluation completion
- Performance target satisfaction

No unverified implementation or measurement is considered complete.
