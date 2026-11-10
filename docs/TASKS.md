# Research Task Specifications

## Purpose

This document records the retained Unity task-objective rules, current SimulatorServer task adapters and remaining task work. The active HTC Research path uses simulator evaluation; sections about local Unity objectives describe retained components, not a local-only experiment mode.

SimulatorServer task adapters own task success/failure and timeout evaluation. Unity owns trial orchestration, visualization and consumption of task state/events from `ResearchSimulationService`.

Current HTC Research requires successful simulator `LoadTask` and `ResetTrial`. The UI does not enable retained local objectives or automatically fall back when simulation is unavailable. See [current experiment flow](EXPERIMENT_FLOW.md) for the per-trial mode/reset boundary.

## Agreed Preparation Boundary

Before each trial, Simulator resets robot and task objects, velocities, task state,
clock and old events. A reused scene still requires reset. Each trial uses a new
Teleop session: HTC confirms successful StopTeleop and finalizes the prior trial,
loads/resets simulation while mode is disabled, then automatically starts the new
session. Client bindings/config, fresh feedback and inputs must be ready before A
can register/start the trial and control. Task clocks start only at StartTrial;
physics need not be frozen during preparation. ResetControl is not used here.

The [lifecycle recommendations](RESEARCH_LIFECYCLE_RECOMMENDATIONS.md) require HTC
Research orchestration/UI changes, not a change to Simulator's mode/reset guard
or the other services. HTC implements these client changes; real ROS/device acceptance remains pending.

## Common Simulator Task Model

Each current research task is implemented as a dm_control Task-compatible `TaskAdapter`.

Current module layout:

```text
src/simulator_server/tasks/
  base.py
  empty.py
  pick_place.py
  push_t.py
  insert_block.py
  registry.py
```

The task adapter owns:

- scene/object metadata
- reset randomization
- task-specific success/failure evaluation
- task metrics
- task event generation
- dm_control lifecycle hooks such as `initialize_episode`, `before_step`,
  `after_step`, `get_observation`, `get_reward`, and `get_termination`

The simulation engine owns the fixed-rate loop, but dm_control `Environment`
owns task hook ordering:

```text
SimulationEngine fixed loop
CommandBuffer latest target -> action
DmControlRuntime.step(action)
dm_control Environment.step(action)
Task lifecycle hooks
snapshot/task metric extraction
```

Standard task states:

```text
not_started
running
success
failure
aborted
timeout
```

Task state is exposed to Unity through:

- `SimulationStateFrame.task_metrics.task_state`
- `SimulationStateFrame.task_metrics.payload_json`
- `StreamTaskEvents`

Task success/failure must not directly stop physics, teleoperation, telemetry, or the trial. Unity receives task state/events and decides trial transitions.

### Timeout and Countdown Ownership

When SimulatorServer is active, task timeout is server-side state. The task adapter owns the task clock, time limit, remaining time calculation, timeout detection, and timeout reason. Unity should not run a second timeout clock for simulator-backed trials.

Unity is display-only for the countdown in simulator mode. The countdown value should be read from `SimulationStateFrame.task_metrics.payload_json`:

```json
{
  "elapsed_seconds": 12.4,
  "time_limit_seconds": 60.0,
  "remaining_seconds": 47.6
}
```

The task adapter should include these fields whenever a task has a time limit:

- `elapsed_seconds`: seconds since `StartTrial` or task start, according to simulator time.
- `time_limit_seconds`: configured limit for the current task/trial.
- `remaining_seconds`: clamped display value, usually `max(0, time_limit_seconds - elapsed_seconds)`.
- `reason`: present when the task reaches a terminal state.

Timeout transitions should emit a discrete task event:

```text
event_type = "task_timeout"
reason = "<task_specific_timeout_reason>"
```

Examples:

```text
pick_place_timeout
push_t_timeout
insert_block_timeout
```

HTC displays `remaining_seconds` and handles server terminal state/events, with manual result controls using the same finish path. The current UI does not run an independent task timeout or provide local fallback.

## Coordinate Conventions

Unity uses Y-up and often evaluates table-plane overlap in X-Z.

MuJoCo normally uses Z-up. SimulatorServer task configs should explicitly declare:

- table plane axes, usually `["x", "y"]`
- insertion axis
- lateral axes
- target frame body/site

Do not silently copy Unity X-Z checks into MuJoCo code without validating axis mapping.

## Current Server Configuration

Values below come from `assets/tasks/<task_type>/task.yaml`; scene geometry and
object poses come from the corresponding YAML/XML. Retained Unity component
fields in the later sections are not the active experiment thresholds.

| Task | Time limit | Current success requirements |
| --- | --- | --- |
| `pick_place` | 60 s | overlap >= 0.7 and linear speed <= 0.02 m/s, held for 0.25 s |
| `push_t` | 120 s | position error <= 0.01 m, yaw error <= 5 degrees, both part overlaps >= 0.75 and speed <= 0.02 m/s, held for 0.2 s |
| `insert_block` | 120 s | lateral/vertical errors <= 0.01 m, insertion depth >= 0.06 m and speed <= 0.02 m/s, held for 0.3 s |

All three adapters evaluate timeout before failure-zone and success checks and
emit one terminal event per reset. PickPlace failure uses projected overlap with
its failure zone; PushT/InsertBlock use the object's position inside their
configured failure box. Contacts and per-trial randomized reset distributions
are not implemented. `ResetTrial` restores configured poses; accepting a random
seed does not imply task positions are randomized.

## PickPlace

### Retained Unity Objective

Unity implementation:

```text
Assets/Scripts/Research/PickPlaceTaskObjective.cs
```

Configured fields:

- `primaryObject`
- `goalZone`
- `failureZone`
- `requiredOverlapRatio = 0.7`
- `timeLimitSeconds = 60`
- `taskSuccessReason = "pick_place_success"`
- `timeoutFailureReason = "pick_place_timeout"`
- `dropFailureReason = "pick_place_drop_to_table"`

Success condition:

```text
primaryObject is not currently selected by XR interaction
AND projected overlap ratio between primary object bounds and goal zone bounds >= 0.7
```

Unity computes overlap using collider world AABBs projected onto X-Z:

```text
overlap_area = overlap_x * overlap_z
object_area = object_bounds.size.x * object_bounds.size.z
ratio = overlap_area / object_area
```

Failure conditions:

```text
elapsed_time >= 60s                         -> pick_place_timeout
primaryObject enters failureZone            -> pick_place_drop_to_table
```

### Simulator Implementation

Task adapter:

```text
PickPlaceTaskAdapter
```

Task configuration describes:

- primary object body or geom
- goal zone footprint
- failure zone footprint
- table plane axes
- overlap threshold
- stable duration threshold
- optional object velocity threshold

Current server-side success condition:

```text
projected_overlap_ratio(primary_object, goal_zone) >= required_overlap_ratio
AND object_linear_speed <= velocity_threshold
AND both conditions hold for required_stable_seconds
```

The simulator has no Unity XR selection state. Current evaluation uses a velocity threshold and stable duration. Semantic hand/object contact-release evaluation remains future work.

Example terminal payload fields (countdown fields are also included):

```json
{
  "reason": "pick_place_success",
  "overlap_ratio": 0.82,
  "stable_seconds": 0.26,
  "object_linear_speed": 0.01
}
```

Task events:

```text
task_success: pick_place_success
task_timeout: pick_place_timeout
task_failure: pick_place_drop_to_table
```

## PushT

### Retained Unity Objective

Unity implementation:

```text
Assets/Scripts/Research/PushTTaskObjective.cs
```

Configured fields:

- `pushTObject`
- `targetPose`
- `objectHorizontalPart`
- `objectVerticalPart`
- `targetHorizontalPart`
- `targetVerticalPart`
- `failureZone`
- `initialYawOffsetDeg = 90`
- `positionToleranceMeters = 0.01`
- `yawToleranceDeg = 5`
- `requiredPartOverlapRatio = 0.75`
- `timeLimitSeconds = 120`
- `taskSuccessReason = "push_t_success"`
- `timeoutFailureReason = "push_t_timeout"`
- `outOfBoundsFailureReason = "push_t_out_of_bounds"`

On start, Unity resets object yaw to:

```text
target yaw + initialYawOffsetDeg
```

Success condition:

```text
horizontal position error <= 0.01m
AND yaw error <= 5deg
AND horizontal part projected overlap >= 0.75
AND vertical part projected overlap >= 0.75
```

Position error is computed in Unity X-Z:

```text
distance((object.x, object.z), (target.x, target.z))
```

Yaw error:

```text
abs(delta_angle(object.eulerAngles.y, target.eulerAngles.y))
```

Failure conditions:

```text
elapsed_time >= 120s              -> push_t_timeout
pushTObject enters failureZone    -> push_t_out_of_bounds
```

### Simulator Implementation

Task adapter:

```text
PushTTaskAdapter
```

Task configuration describes:

- T object root body
- horizontal part geom/body
- vertical part geom/body
- target pose site/body
- target horizontal footprint
- target vertical footprint
- failure bounds
- table plane axes
- yaw axis
- initial yaw offset
- position/yaw/overlap tolerances

Reset behavior:

```text
object pose = objects[].initial_pose position and quaternion
object qvel = 0
```

Current reset uses the object pose in `objects[]`. The current quaternion encodes 90 degrees of yaw; the adapter does not dynamically derive it from `initial_yaw_offset_degrees` or target yaw. Change the object quaternion when changing reset orientation.

Server-side success condition:

```text
plane_position_error <= position_tolerance
AND yaw_error <= yaw_tolerance
AND projected_overlap(horizontal_part, target_horizontal) >= required_part_overlap_ratio
AND projected_overlap(vertical_part, target_vertical) >= required_part_overlap_ratio
AND object_linear_speed <= velocity_threshold
AND all conditions hold for required_stable_seconds
```

Example terminal payload fields (countdown fields are also included):

```json
{
  "reason": "push_t_success",
  "position_error_m": 0.006,
  "yaw_error_deg": 2.1,
  "horizontal_overlap_ratio": 0.81,
  "vertical_overlap_ratio": 0.79,
  "stable_seconds": 0.21,
  "object_linear_speed": 0.01
}
```

Task events:

```text
task_success: push_t_success
task_timeout: push_t_timeout
task_failure: push_t_out_of_bounds
```

## InsertBlock

### Retained Unity Objective

Unity implementation:

```text
Assets/Scripts/Research/InsertBlockTaskObjective.cs
```

Configured fields:

- `insertBlock`
- `targetPose`
- `failureZone`
- `lateralToleranceMeters = 0.01`
- `verticalToleranceMeters = 0.01`
- `requiredInsertionDepthMeters = 0.04`
- `requiredStableSeconds = 0.3`
- `timeLimitSeconds = 120`
- `taskSuccessReason = "insert_block_success"`
- `timeoutFailureReason = "insert_block_timeout"`
- `outOfBoundsFailureReason = "insert_block_out_of_bounds"`

Success condition:

Unity transforms the block world position into the `targetPose` local frame:

```text
local_offset = targetPose.InverseTransformPoint(insertBlock.position)
```

Then checks:

```text
abs(local_offset.x) <= lateralToleranceMeters
AND abs(local_offset.y) <= verticalToleranceMeters
AND local_offset.z >= requiredInsertionDepthMeters
AND condition remains true for requiredStableSeconds
```

Failure conditions:

```text
elapsed_time >= 120s              -> insert_block_timeout
insertBlock enters failureZone    -> insert_block_out_of_bounds
```

### Simulator Implementation

Task adapter:

```text
InsertBlockTaskAdapter
```

Task configuration describes:

- insert block body
- socket or target frame site/body
- insertion axis
- lateral axes
- failure bounds
- lateral tolerance
- vertical tolerance
- required insertion depth
- required stable seconds
- optional velocity thresholds

Server-side success condition:

```text
offset = block world position - target body world position
AND lateral error <= lateral_tolerance
AND vertical error <= vertical_tolerance
AND insertion depth >= required_depth
AND condition stable for required_stable_seconds
AND block linear speed <= velocity_threshold
```

The retained Unity objective uses target-local Z for insertion. The current
server instead reads world-axis components of the position offset; it does not
rotate into the target body's frame or check block orientation. Its active
configuration is:

```yaml
insertion_axis: x
insertion_sign: 1
lateral_axis: y
vertical_axis: z
```

A rotated socket therefore needs a corresponding implementation change before
claiming target-local insertion evaluation.

Example terminal payload fields (countdown fields are also included):

```json
{
  "reason": "insert_block_success",
  "lateral_error_m": 0.006,
  "vertical_error_m": 0.004,
  "insertion_depth_m": 0.065,
  "stable_seconds": 0.31
}
```

Task events:

```text
task_success: insert_block_success
task_timeout: insert_block_timeout
task_failure: insert_block_out_of_bounds
```

## Unity Client Integration

HTC `ResearchSimulationClient` consumes `SimulationStateFrame.task_metrics` and
starts `StreamTaskEvents` alongside the state stream. If the event RPC is
unimplemented, it retains task metrics from the state stream; this is not a
fallback to local physics or task evaluation.

`ResearchUIManager` matches the current trial ID, guards against duplicate
terminal handling and maps simulator states/events to results:

| Simulator state/event | HTC result |
| --- | --- |
| `success` / `task_success` | `completed` |
| `failure` / `task_failure` | `failed` |
| `timeout` / `task_timeout` | `failed` |
| `aborted` / `task_aborted` | `aborted` |

The reason comes from the task update, then falls back to event type or task
state. HTC displays the server countdown. Trial completion goes through
StopTeleop, simulator stop and telemetry finalization before loading/resetting
the next trial and creating its new Teleop session.
See [Current Research Experiment Flow](EXPERIMENT_FLOW.md).

## Implementation Status and Order

Completed foundations:

- `empty` task adapter.
- `TaskAdapter` base class, now subclassing dm_control's `Task`.
- `SimulationEngine` task event queue.
- gRPC `StreamTaskEvents` reads from the engine event queue.
- ROS2 robot control bridge foundation for `/switch_teleoperation`, `/joint_data`, and `/joint_states`.
- task-local `task.yaml` configuration files under `assets/tasks/<task_type>/`.
- robot asset selection by `LoadTask(robot_type, task_type)` through `robot_assets[robot_type]`.
- viewer scene reload on gRPC `LoadTask`.
- first server-side adapters and scene fragments for `pick_place`, `push_t`, and `insert_block`.
- HTC task-metric/event consumption, server countdown display and terminal-result handling.

Recommended next order:

1. Done: validate robot ROS2 control end-to-end with `empty`.
2. Tune the `pick_place`, `push_t`, and `insert_block` scene geometry in the dm_control viewer.

Current server-side tuning item:

- Adjust robot base height through `asset.base_offset` in each referenced robot config
  listed by `robots.configs` in `configs/simulator_server.yaml`. This offset is robot-specific and is
  applied only to the selected robot's top-level MJCF bodies. Task tables,
  objects, goal zones, failure zones, and initial poses should be defined
  directly in task XML/YAML world coordinates.

TODO:

1. Validate task state transitions end-to-end through Unity using
   `SimulationStateFrame.task_metrics`.
2. Validate the implemented [lifecycle](RESEARCH_LIFECYCLE_RECOMMENDATIONS.md), first Launch and consecutive trials with real services; event consumption already exists.
3. Add optional ROS2 `/research/sim/state` and `/research/sim/event`
   publication from the engine frame/event queues.
4. Add contact extraction and semantic contact IDs when task logic needs
   release/contact conditions.
5. Implement weak hold behavior for non-control movable joints.
6. Add per-task reset distributions/randomization.

## Risks and Checks

- Unity and MuJoCo coordinate frames differ; configure axes explicitly.
- Unity collider AABBs do not map directly to MuJoCo geoms; define footprints/sites in task config.
- Simulator has no XR selected state; replace with stability/contact-release logic.
- `object_id` values must match Unity `ResearchTrackableObject.ObjectId` so `ResearchSimulationClient` can bind object poses.
- `task_type` strings must match Unity `TaskScenarioManager` definitions and SimulatorServer task registry keys.

## Research pause and PickPlace target alignment (2026-11-04)

`SetTrialPaused(trial_id, paused)` is idempotent for the active running task. Physics and observations continue, while task evaluation, elapsed time, timeout and stable-success dwell time pause together. Resume excludes all paused simulation time; reset clears the pause state. Stale trial IDs and terminal tasks cannot be paused/resumed.

PickPlace uses the visible `receiver` as its goal: center `[0.40, 0.1, 1.02]`, footprint `0.08 × 0.08 m`, matching the scene marker. Its 70% overlap, 0.25-second stable dwell and 60-second active-time limit are unchanged.
