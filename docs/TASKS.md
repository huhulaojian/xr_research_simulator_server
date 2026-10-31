# Research Task Specifications

## Purpose

This document records the current Unity-side task objective logic and the target SimulatorServer implementation plan.

The new architecture moves task success/failure evaluation from Unity into SimulatorServer task adapters. Unity remains responsible for trial orchestration, visualization, and receiving task state/events from `ResearchSimulationService`.

Unity-side task objectives should remain available as fallback behavior when SimulatorServer is disabled. When SimulatorServer is active, server task state should become the source of truth.

## Common Simulator Task Model

Each research task should be implemented as a dm_control Task-compatible `TaskAdapter`.

Recommended module layout:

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

Unity should update the visible countdown from `remaining_seconds` while the simulator is active, and should finish/fail the trial only after receiving the server task state/event. When SimulatorServer is disabled, Unity's existing local task objectives remain the fallback owner of timeout and countdown.

## Coordinate Conventions

Unity uses Y-up and often evaluates table-plane overlap in X-Z.

MuJoCo normally uses Z-up. SimulatorServer task configs should explicitly declare:

- table plane axes, usually `["x", "y"]`
- insertion axis
- lateral axes
- target frame body/site

Do not silently copy Unity X-Z checks into MuJoCo code without validating axis mapping.

## PickPlace

### Current Unity Objective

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

Scene config should define:

- primary object body or geom
- goal zone footprint
- failure zone footprint
- table plane axes
- overlap threshold
- stable duration threshold
- optional object velocity threshold

Suggested first server-side success condition:

```text
projected_overlap_ratio(primary_object, goal_zone) >= required_overlap_ratio
AND object is stable for required_stable_seconds
```

The Unity concept of "still selected" does not exist on the simulator side. Replace it with stability or release/contact semantics:

- first version: velocity below threshold for a short stable window
- later version: no active hand-object contact, if semantic contacts are available

Suggested metrics payload:

```json
{
  "reason": "pick_place_success",
  "overlap_ratio": 0.82,
  "stable_seconds": 0.24,
  "object_linear_speed": 0.01
}
```

Task events:

```text
task_success: pick_place_success
task_failure: pick_place_timeout
task_failure: pick_place_drop_to_table
```

## PushT

### Current Unity Objective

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

Scene config should define:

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
object pose = initial position with yaw = target_yaw + initial_yaw_offset
object qvel = 0
```

Server-side success condition:

```text
plane_position_error <= position_tolerance
AND yaw_error <= yaw_tolerance
AND projected_overlap(horizontal_part, target_horizontal) >= required_part_overlap_ratio
AND projected_overlap(vertical_part, target_vertical) >= required_part_overlap_ratio
```

Suggested metrics payload:

```json
{
  "reason": "push_t_success",
  "position_error_m": 0.006,
  "yaw_error_deg": 2.1,
  "horizontal_overlap_ratio": 0.81,
  "vertical_overlap_ratio": 0.79
}
```

Task events:

```text
task_success: push_t_success
task_failure: push_t_timeout
task_failure: push_t_out_of_bounds
```

## InsertBlock

### Current Unity Objective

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

Scene config should define:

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
block position transformed into target frame
AND lateral error <= lateral_tolerance
AND vertical error <= vertical_tolerance
AND insertion depth >= required_depth
AND condition stable for required_stable_seconds
AND optionally block velocity below threshold
```

The Unity implementation uses local Z as insertion depth. SimulatorServer should make this an explicit config field, for example:

```yaml
insertion_axis: z
lateral_axes: [x]
vertical_axis: y
```

Suggested metrics payload:

```json
{
  "reason": "insert_block_success",
  "lateral_error_m": 0.006,
  "vertical_error_m": 0.004,
  "insertion_depth_m": 0.045,
  "stable_seconds": 0.31
}
```

Task events:

```text
task_success: insert_block_success
task_failure: insert_block_timeout
task_failure: insert_block_out_of_bounds
```

## Unity Client Integration

When SimulatorServer is active, Unity should not rely on local task objectives for success/failure.

Current client behavior already moves in this direction:

```text
ExperimentManager.BeginTrial(runUnityTaskRuntime: !IsResearchSimulationActive())
```

Required client-side addition:

- consume `SimulationStateFrame.task_metrics`
- optionally consume `StreamTaskEvents`
- trigger `CompleteTrial`, `FailTrial`, or `AbortTrial` based on server task state
- guard against duplicate trial completion

Recommended first implementation:

```text
task_state == "success"            -> CompleteTrial(reason)
task_state == "failure"            -> FailTrial(reason)
task_state == "timeout"            -> FailTrial(reason)
```

The reason should be read from `payload_json.reason` when present.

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
2. Add Unity `StreamTaskEvents` consumption for richer UI/event handling.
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
