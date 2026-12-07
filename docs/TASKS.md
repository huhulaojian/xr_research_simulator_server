# Research Task Specifications

## Purpose

This document records the current SimulatorServer task adapters, Unity integration and remaining task work. The HTC Research path uses simulator evaluation; legacy Unity task-objective components and their local thresholds have been removed.

SimulatorServer task adapters own task success/failure and timeout evaluation. Unity owns trial orchestration, visualization and consumption of task state/events from `ResearchSimulationService`.

Current HTC Research requires successful simulator `LoadTask` and `ResetTrial`. There is no local objective fallback when simulation is unavailable. See [current experiment flow](EXPERIMENT_FLOW.md) for the per-trial mode/reset boundary.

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
object poses come from the corresponding YAML/XML. Unity local objective
components, thresholds and start/stop entry points have been removed. The
simulator is the sole source of automatic task outcomes and countdown values;
Unity zone components only record entry/exit interactions.

The HTC task prefabs map MuJoCo `(x, y, z)` to Unity `(-y, z, x)`.
Their saved object/target poses match the server's configured initial poses,
including PushT's initial 90-degree MuJoCo yaw (Unity Y = -90 degrees).
PickPlace's XML initial pose also matches its YAML reset pose.
Table size overrides belong to each task prefab: Unity X/Y/Z sizes are
`0.70/0.08/0.70 m` for PickPlace and `0.70/0.08/0.80 m` for PushT/InsertBlock.
The shared Unity table prefab is unchanged.
InsertBlock uses a circular sleeve (32 convex wall strips plus a closed back) and a unit-scale
`insert_block_target` child of the freely movable receiver at the entrance,
0.09 m before the sleeve center.
The entrance pose is synchronized using `insert_block_target`; its non-colliding
visual is hidden in both clients so an opaque plate cannot obscure the opening.
The blue receiver and orange peg use task-specific Unity materials matching
the simulator colors.

| Task | Time limit | Current success requirements |
| --- | --- | --- |
| `pick_place` | 60 s | table contact, overlap >= 0.75 and linear speed <= 0.02 m/s, held for 0.25 s |
| `push_t` | 120 s | both rotated part overlaps >= 0.65, held continuously for 0.2 s; no position, angle, speed or hand-release gate |
| `insert_block` | 120 s | tip depth 50–180 mm plus 0.5 mm contact tolerance and a bore-fit check, held for 0.3 s; grasp recognition is not required |

All three adapters evaluate timeout before confirmed drop and success checks,
and emit one terminal event per reset. The old table-edge failure regions have
been removed. Actual contact between any task-object geom and the configured
ground geom immediately confirms a drop, without a dwell or height requirement.
Only contacts with distance <= 0 and an active constraint count; margin-only
proximity, table/socket contacts and other objects touching ground do not count.
Alternatively, a drop is confirmed when the highest point of the whole object
stays more than 0.05 m below the tabletop for 0.2 seconds. With the current
1.02 m tabletop, the object's highest point must be below 0.97 m. Reaching the
height boundary or recovering above it resets the drop timer; pauses do not
count toward the dwell. This height-based rule applies in every horizontal
direction, does not require ground contact or hand release, and can also fail
an object deliberately held below the threshold for the required duration.

Both rules are inactive while the trial is paused; ground contact still present
on resume fails immediately. Timeout retains priority over either drop rule.

`drop_failure` names the ground geom (`ground_geom: ground`), table and object box geoms and configures
`clearance_meters` and `required_seconds`. Height bounds use current geom
positions, rotations and half-sizes, including both T parts. While below the
threshold, success dwell is reset so planar overlap cannot win before the drop
is confirmed. Payloads include `object_top_height_m`, `table_top_height_m`,
`drop_height_threshold_m`, `drop_below_threshold`, `drop_seconds` and
`object_ground_contact`. Both failure paths retain the `<task>_object_dropped`
reason; the contact flag distinguishes the immediate ground-contact path.

`ResetTrial` restores configured poses and clears drop/success timers;
accepting a random seed does not imply task positions are randomized.

## PickPlace

### Simulator Implementation

Task adapter:

```text
PickPlaceTaskAdapter
```

Task configuration describes:

- primary object body or geom
- support surface body (`table`)
- goal zone footprint
- drop height clearance and continuous dwell
- table plane axes
- overlap threshold
- stable duration threshold
- optional object velocity threshold

Current server-side success condition:

```text
projected_overlap_ratio(primary_object, goal_zone) >= required_overlap_ratio
AND primary_object has an active, touching contact with support_surface_body
AND object_linear_speed <= velocity_threshold
AND all conditions hold for required_stable_seconds
```

The overlap threshold is 75%. Contact is read from MuJoCo's active object/table
constraints with non-positive separation; proximity alone, touching the ground,
or hand contact does not satisfy placement. Losing table contact resets the
stable timer. Hand release is not required: an object resting on the table can
succeed while still touched or held by the hand. The linear speed threshold
(0.02 m/s), stable duration (0.25 s), and active-time limit (60 s) are unchanged.

Example terminal payload fields (countdown fields are also included):

```json
{
  "reason": "pick_place_success",
  "overlap_ratio": 0.82,
  "table_contact": true,
  "stable_seconds": 0.26,
  "object_linear_speed": 0.01
}
```

Task events:

```text
task_success: pick_place_success
task_timeout: pick_place_timeout
task_failure: pick_place_object_dropped
```

## PushT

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
- drop height clearance and continuous dwell
- table plane axes
- yaw axis
- initial yaw offset
- per-part overlap threshold and continuous dwell duration
- target position/yaw for diagnostic error metrics

Reset behavior:

```text
object pose = objects[].initial_pose position and quaternion
object qvel = 0
```

Current reset uses the object pose in `objects[]`. The current quaternion encodes 90 degrees of yaw; the adapter does not dynamically derive it from `initial_yaw_offset_degrees` or target yaw. Change the object quaternion when changing reset orientation.

Server-side success condition:

```text
projected_overlap(horizontal_part, target_horizontal) >= required_part_overlap_ratio
AND projected_overlap(vertical_part, target_vertical) >= required_part_overlap_ratio
AND all conditions hold for required_stable_seconds
```

Each part must independently cover at least 65% of its own projected area for
0.2 seconds; the ratios are not averaged. If either part falls below threshold,
the dwell restarts. Intersections use the actual table-plane rotated rectangles,
including the rotation of both centers and corners, rather than unrotated boxes
or axis-aligned bounding boxes. Target part centers are world-plane positions;
their sizes are local-axis dimensions, oriented by `target_pose.yaw_degrees`.

Position error, shortest absolute yaw error modulo 360 degrees, and linear speed
remain in the payload for analysis but do not gate success. Hand release is not
checked. Positive and negative rotations are judged by resulting overlap. A T
turned 180 degrees about its root fails because its stem no longer overlaps the
target stem, not because of a separate angle limit. The 120-second active-time
limit is unchanged; the shared drop rule above applies.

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
task_failure: push_t_object_dropped
```

## InsertBlock

### Simulator Implementation

Task adapter:

```text
InsertBlockTaskAdapter
```

The left hand directly grasps the rear exterior of a red circular sleeve;
the right hand holds a light-blue cylinder. Both remain free rigid bodies with
gravity and collision response. No handle, attachment, snap or pose correction
is used. The task ID remains `insert_block` for the existing study allocation.

- Sleeve: nominal 65 mm outer diameter, 45 mm clear bore, 180 mm hollow length
  plus an 8 mm closed back, 40 g. The 32-sided shell has a 65.3 mm corner diameter.
- Cylinder: 35 mm diameter, 140 mm length, 60 g.
- The entrance is an independent top-level `insert_block_target` body, without
  geometry or joints. The insertion task updates it from the live receiver pose
  and `target_frame_offset: [-0.09, 0, 0]` in its existing initialization and
  `after_step` callbacks, including paused and non-running states. Kinematics
  refreshes the reference without advancing physics or constraining either free
  object. Existing judgement, rear-grip checks and state export read this same
  pose; no new task/runtime interface or wire protocol is introduced.
- MuJoCo initial positions: receiver `[0.48, 0.14, 1.0276572536]`, cylinder
  `[0.48, -0.16, 1.0125]`, entrance `[0.48, 0.05, 1.0276572536]`.
  Both body frames have 90-degree yaw. The native cylinder geom's Z axis is
  additionally rotated to the body's X insertion axis.

Success uses the moving entrance frame. `insertion_depth_m` now measures the
leading cylinder tip, not its center; `center_depth_m` retains the center offset.
For an aligned cylinder, tip depth = center depth + 0.07 m. At least 50 mm must
enter the bore for 0.3 active seconds. The maximum follows the 180 mm physical
cavity, with 0.5 mm solver-contact tolerance at its wall and back. The finite
cylinder section actually inside the bore is checked; a fully inserted rod must
not be rejected by extrapolating its axis back to an entrance it no longer spans.
The projected cylinder cross-section must fit the 22.5 mm bore radius. This
replaces the previous extra 3 mm offset / 3 degree angle limits and 50–65 mm
window, which rejected natural wall contact and deeper insertion.

`success_rule_version=round_insert_v3` removes grasp recognition from the success
condition (`require_bimanual_grasp: false`). Insertion to the required depth and
continuous bore fit for 0.3 active seconds are sufficient, even when neither hand
has been recognized as grasping. `bimanual_held`, `bimanual_grasp_seen`, and
`grasp_satisfied` remain contact observations only; a false value does not block
success. Left receiver grasp observations still count only behind 100 mm from
the mouth, and grasp history clears at reset/start. Dropped objects still fail
and the stable geometry dwell still clears when the insertion moves out of
alignment. The asset generator preserves this rule when regenerating assets.

The completed 12-Trial pilot used the prior rule and records four natural
insertion timeouts despite the operator reporting insertion. Original outcomes
remain unchanged. Re-evaluation of recorded state is diagnostic, not new physics
or headset acceptance; the revised rule still requires targeted device retesting.

The insertion tabletop uses `condim=6`, friction `[0.8, 0.004, 0.003]`, and
priority 3 so actual cylinder/table contacts include rolling resistance. MuJoCo's
last coefficient is a rolling-friction length (3 mm), not a unitless coefficient.
Hand/object contacts retain the hand's priority-2 contact profile. No joint
locking, position restoration or artificial object damping is used. In the
production-scene rolling test, an initial 0.1 m/s rolling velocity travels
4.31 mm; a 0.00001 m rolling-resistance control travels 98.14 mm in one second.
See [MuJoCo contact parameters](https://mujoco.readthedocs.io/en/stable/modeling.html#contact-parameters)
and the [current insertion review](../../xr_research_analysis/reports/research-study-readiness/index.html#tasks).

Dropping either body fails the attempt. Drop detection supports rotated boxes
and cylinders, including the sleeve back and complete wall union. Receiver
drops emit `insert_block_receiver_dropped`; cylinder drops retain
`insert_block_object_dropped`. Pause excludes task time while physics continues;
reset restores both bodies and clears the two drop dwells. The time limit stays
120 seconds. Geometry, rear-grip, bore-fit and drop metrics remain recorded.

Regenerate the server scene/config and matching Unity mesh together:

```bash
python scripts/generate_round_insert_assets.py --htc-project ../XRTELEOPHTC
```

Then run Unity `HtcResearchRoundInsertSetup.Apply` (or the matching ARGUS/HTC
menu entry). The generator is the dimension source; committed XML/YAML/OBJ/JSON
are the assets consumed by the two applications.

Example terminal payload fields (countdown fields are also included):

```json
{
  "reason": "insert_block_success",
  "lateral_error_m": 0.001,
  "vertical_error_m": 0.001,
  "insertion_depth_m": 0.055,
  "stable_seconds": 0.31
}
```

Task events:

```text
task_success: insert_block_success
task_timeout: insert_block_timeout
task_failure: insert_block_object_dropped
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

PickPlace uses the visible `receiver` as its goal: center `[0.40, 0.1, 1.02]`, footprint `0.08 × 0.08 m`, matching the scene marker. It requires 65% overlap and actual table contact, with a 0.25-second stable dwell and 60-second active-time limit. Hand release is not required.

## 离散手势关节的命令准入

`configs/robot_c02_brainco_arms.yaml` 显式列出 22 个 `discrete_joint_names`，仅包含 BrainCo 手指关节。这些有限数值的目标可以随手势直接切换，不参与连续关节的 `max_target_jump` 比较；整帧的关节名称、完整性与数值有效性检查仍执行。手臂、手腕、头部继续使用原跳变限制，遥操服务端的关节跟踪保护没有更改。切换机器人或重置未指定该策略时，离散关节名单清空，避免策略串用。

原因：对全部关节统一使用 0.25 rad 跳变门槛，会因一个手指手势切换拒收整帧，冻结正常腕部目标并间接触发遥操跟踪保护。该修正不改变 MuJoCo 碰撞体、接触动力学或执行器参数。真实碰撞或腕部跟踪异常仍可触发保护。


## BrainCo 纯物理限力候选（研究员开发复测）

C02 模型的 brainco_finger 为 kp=10、armature=0.001、被动阻尼 0.12。四指每关节正向闭合上限 0.15 N·m，thumb 子类 0.6 N·m；负向张开均为 0.6 N·m。此处是有界的位置阻抗伺服，无积分累积、无接触力传感闭环、无物体附着。不是已验证的稳定抓握方案。

robot_c02_brainco_arms.yaml 的 finger_motion 显式启用 22 个手指目标的每手协调限速（闭合 3、张开 6 rad/s）。正/负方向按各关节坐标定义；手势仍由遥操配置决定，默认 grasp 不变。重置/停控从测得姿态初始化，手臂/手腕/头部准入和追踪保护保持原值。finger_control 写入状态与权威自然终态 payload，含 profile_id、力矩上限、当前 Trial 观测峰值、object_attachment=false；不是完整接触力遥测。

手指接触仍使用原几何，设置 condim=6、friction=[1.2,0.004,0.0002]、solref=[0.02,1]、solimp=[0.9,0.95,0.001]、priority=2。三个任务桌面 priority=3，保留刚性支撑参数。C02 使用 implicitfast、elliptic、impratio=10 和 5 ms 步长。这些是待验仿真参数，不是实测材料标定。

离线抓握台架已改为归档驱动的近似动力学重放。原右手组件的固定 mocap 姿态、100% 闭合、无限平面支撑与实机不一致，原 0/24 不作为当前实机抓握失败依据；历史源脚本与结果保留在 HTC 项目的 grasp-benchmark-reconciliation / compliant-grasp-practice-plans 证据目录。

当前从 Trial 的 acquisition_trial 引用加载冻结完整模型/任务场景并校验归档和每个文件的哈希；恢复初始机器人反馈与物体姿态，按源 UTC→模拟时刻映射重放真实已准入 ROS 关节目标。物体只在初始化赋值，此后由物理演化；没有 mocap、附着或位姿修正。材料/控制参数未改。眼动 AOI 的姿态恢复/求交工具仍不推进物理。

```sh
MUJOCO_GL=disable PYTHONPATH=src python scripts/benchmark_brainco_grasp.py \
  --trial-dir /absolute/path/to/recorded/pick_place_trial \
  --gesture-config ../xr_teleop_server_lite/configs/end_effectors/brainco_hand.yaml \
  --output /absolute/path/grasp-benchmark.json
```

可重复 --trial-dir；搬迁资产归档后可用 --archive-root 指定 acquisition_assets 目录。--baseline-only 只重放基线；默认每条路径含基线和 10 个单因素扰动：物体 x/y 初始位置 ±2 mm、右手腕 yaw/pitch 目标 ±1°、命令时序 ±5 ms，非全因素组合。CLI 完整通过返回 0，有失败返回 1，输入/资产不匹配明确报错，不回退到当前源资产。

验收复用生产 PickPlaceTaskAdapter，并额外要求起点手/物体穿插≤1 mm、物体底部离桌>2 cm 连续≥3 s、该阶段水平包围盒跨度≥8 cm、实际拇指对向接触覆盖≥90%，之后张手脱离对向夹持并在桌面低速稳定≥0.25 s。基线相对记录的最大物体轨迹偏差≤1 cm，不能用目标区重叠或重放对象位姿冒充抓握。工程阈值不作为被试排除规则。

2026-11-23：两条真实 Pick Place 路径及局部扰动 22/22 通过，基线最大轨迹偏差约 5.5/2.9 mm；保持张手的两个反例正确失败。专项 18/0、Simulator 全量 346/0。当前记录没有完整积分检查点或应用命令 tick，初态采用最近反馈、未记录关节保留默认值，因此是近似重放；不推断其他操作者/物体/任意姿态，也不替代实机追踪保护。现行 APK、控制参数、ARGUS 资产未改，无需为台架修正重启服务。


## Initial workspace revision (2026-11-23)

All three table tops are 0.99 m in robot/task coordinates (previously 1.02 m). Initial object and receiver heights decrease by the same 0.03 m; robot base, ground, dimensions, contact settings and success thresholds are unchanged. Push T receiver/target X moves from 0.55 to 0.40 m while its starting object remains at X=0.35 m; the two part-overlap target centers and reset metadata match the visible target. Insertion sleeve and cylinder move together from X=0.55 to X=0.48 m, retaining their 0.30 m lateral spacing and mouth-local transform. A 0.45 m candidate intersected the initial left pinky and was rejected.

The HTC client uses shared light-blue object/red receiver materials independently of the MuJoCo source display colors. Position-only seven-DOF IK screening and zero initial robot/object contacts support these placements; neither proves collision-free motion, stable grasping or human comfort. Existing pressure/release, drop and bimanual task-recognition regressions remain required.
