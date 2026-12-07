# Project Description

## Name

XR Research Simulator Server

## Purpose

The XR Research Simulator Server is an independent server-side simulation service for XR teleoperation research. It uses `dm_control` as the simulation backend. Teleoperation commands arrive through local ROS2 topics from TeleopServer, and optional simulator data can be exposed as ROS2 topics for passive recording by the telemetry server. Unity integration is exposed through the `ResearchSimulationService` gRPC protocol.

The goal is to keep simulation, telemetry, and teleoperation as three separate projects with clear responsibilities.

For implementation details and service contracts, see [Architecture](ARCHITECTURE.md).
For task-specific success/failure rules, see [Research Task Specifications](TASKS.md).
For current HTC orchestration and the per-trial session and ROS mode/reset boundary, see [Current Research Experiment Flow](EXPERIMENT_FLOW.md). [Lifecycle recommendations](RESEARCH_LIFECYCLE_RECOMMENDATIONS.md) define the agreed target; HTC implements its client changes; real ROS/device acceptance remains pending.

## System Role

This project sits beside two other services:

- `xr_teleop_server_lite`: existing teleoperation/control service.
- `xr_research_telemetry_server`: experiment metadata and telemetry data registry.
- `xr_research_simulator_server`: this project, responsible for server-side task simulation.

The existing teleop server already uses ROS2 to control the real robot or simulation backend. Research services should preserve that style: Unity orchestrates service lifecycle through gRPC, while local simulation control and observation use ROS2 topics.

Unity can connect to all three independently:

```text
TeleopService              -> port 50051
ResearchTelemetryService   -> port 50061
ResearchSimulationService  -> port 50062
```

The services should not call each other directly through gRPC. TeleopServer may interact with the simulator through ROS2 control topics and services on the same host. Telemetry is passive and subscribes to ROS2 topics; this simulator should not depend on telemetry being online.

The core design principle is that this project should first be a simulator, then expose service bindings for clients. gRPC handlers are Unity-facing lifecycle and streaming bindings only; simulator control, robot following, ROS2 integration, task stepping, and physics behavior belong in the simulator runtime layer.

## Agreed Research Preparation Boundary

Before every Research trial, Simulator resets both robot and task objects, including
velocities, task evaluation, clock and old events. Each trial uses its own Teleop
session. HTC confirms StopTeleop success and finalizes the previous trial, then
loads/resets simulation before automatically creating the next Teleop session.
After client scene/config synchronization and fresh feedback/input readiness, HTC
waits for A before registration, StartTrial and StartControl. Preparation is outside
the next recording window. Pause/Resume apply within a trial; ResetControl is not
part of preparation. B exits research and cancels further preparation.

Existing mode-disabled load/reset restrictions remain unchanged. Implementation
changes are limited to HTC Research orchestration, resources, UI and buttons;
see the [lifecycle recommendations](RESEARCH_LIFECYCLE_RECOMMENDATIONS.md).

## Primary Goals

- Run research task simulation outside Unity.
- Use `dm_control`/MuJoCo as the physics backend.
- Subscribe to TeleopServer ROS2 joint data and use it to drive the simulated robot.
- Publish standard ROS2 joint state after scene load for other services to observe.
- Keep robot assets and joint names aligned with `xr_teleop_server_lite`.
- Stream simulation state to Unity at a requested rate.
- Provide robot config and task object initial poses through `SceneConfig`.
- Keep task logic modular and independent per task.
- Leave the existing teleoperation server untouched.
- Optionally publish simulator state and task events as ROS2 topics for passive telemetry recording.

## Initial API Surface

The protocol is copied from Unity's `Assets/Scripts/XrTeleopServer/research_simulation.proto`.

### ResearchSimulationService

- `LoadTask`: creates or loads a task scene for `robot_type + task_type`.
- `ResetTrial`: resets the scene using `TrialContext` and random seed.
- `StartTrial`: sets active trial attribution and starts the task lifecycle/clock; physics already runs after scene load.
- `StopTrial`: clears active trial attribution and stops the task lifecycle; it does not disable ROS teleoperation mode or stop physics.
- `StreamSimulationState`: always streams trial/time/task metrics and honors each subscription’s `include_robot`, `include_objects`, and `include_contacts` flags. HTC uses Teleop measured/preview for robot display and requests `include_robot=false`; this removes the robot field from its wire payload without changing ROS feedback or other subscribers. The protocol has a contacts field, but contact extraction is not implemented.
- `StreamTaskEvents`: streams task-level discrete events.

## Runtime Design

The implementation is split into:

- gRPC service layer: protocol translation and Unity request handling only.
- runtime interface: backend-independent simulation API.
- `DmControlRuntime`: dm_control `Physics`/`Task`/`Environment` implementation.
- ROS2 bridge: `/motion/upper_body_debug`, `/control_mux/input/teleop/joint_cmd`, and `/joint_states` integration.
- joint position controller: target buffering, target jump limiting, and actuator control.
- task registry: maps task types such as `pick_place`, `push_t`, and `insert_block` to MJCF assets.
- fixed-rate physics loop: keeps simulation running independently of Unity gRPC streams.
- `SimulationEngine`: the single owner of the fixed-rate simulation loop and active runtime.
- `CommandBuffer`: an independent control-layer object that validates and stores the latest accepted joint command.
- `TaskAdapter`: dm_control Task-compatible task-specific scene/reset/metric/event logic.

The first implementation supports placeholder scene configs when MJCF files are not present, so protocol integration can be tested before final assets are ready.

Simulator-specific logic should not live in the gRPC service layer. The expected module boundaries are:

```text
services.py
  Unity gRPC binding and protobuf conversion only

core/
  SimulationEngine, latest state snapshot, trial attribution, event queue

runtime/
  backend-specific dm_control Environment construction, load/reset/single-step/state extraction

ros/
  ROS2 node, topic subscribers/publishers, service handlers

control/
  joint position command buffer and actuator control policy

robots/
  Simulator-owned robot snapshot loading, joint ordering, asset/actuator validation

tasks/
  dm_control Task-compatible adapter base class, task registry, task-specific scene/object/metric logic
```

`SimulationEngine` is the only loop owner. It owns the fixed-rate physics loop, active runtime, active task adapter, latest state snapshot, active trial attribution, and task event queue. `DmControlRuntime` should not create service threads or own the fixed loop; it should construct a dm_control `Environment`, then load/reset/step/extract state when called by the engine.

`CommandBuffer` is independent from both ROS2 and MuJoCo. ROS2 writes named `/control_mux/input/teleop/joint_cmd` commands into it, the buffer validates names/lengths/jumps/staleness, and the engine reads the latest accepted target during stepping.

`TaskAdapter` subclasses dm_control's task model, and its lifecycle is driven by dm_control `Environment.step(action)` rather than by a hand-written hook sequence in gRPC or ROS code. Task-specific reset randomization, metrics, success/failure checks, rewards/termination, and event emission should stay in the task layer.

The simulator runs its own fixed-rate physics loop in headless mode. `StartTrial` and `StopTrial` control trial attribution and task lifecycle, not whether physics exists or steps. gRPC state streaming should read the latest simulation frame rather than being the only driver of simulation stepping.

## ROS2 Control and Observation Model

ROS2 is used as an internal local-PC integration layer, not as the Unity-facing client API. Unity still controls high-level lifecycle through gRPC.

The simulator exposes both TeleopServer `joint_base` and `fake_joints` interfaces
at startup. `joint_base` uses `/control_mux/input/teleop/joint_cmd`
(`crb_ros_msg/msg/UpperJointData`) with `/motion/upper_body_debug` (SetBool).
`fake_joints` uses `/joint_data` (`sensor_msgs/msg/JointState`) with
`/switch_teleoperation` (SetBool), matching the current `xr_teleop_server_lite`
`RL` branch C02 selection. Both share enable state, command validation, hold
behavior, `/motion/status`, and measured `/joint_states` feedback; use one
transport at a time. Fixed-base simulation validates then ignores only the
configured base pseudo-joints in fake-joints messages. The `joint_base` flow
below also applies to `fake_joints` with these endpoint substitutions.

At server startup, this simulator exposes a ROS2 service for teleoperation mode (enabling requires loaded physics):

- `/motion/upper_body_debug` as `std_srvs/srv/SetBool`
- `{data: true}` starts teleoperation.
- `{data: false}` stops teleoperation.

TeleopServer activates the configured ROS mode service during session start and deactivates it during session end. `StartControl`/`StopControl` manage command output within that session; `StopControl` alone does not disable simulator mode.

At server startup, this simulator subscribes to:

- `/control_mux/input/teleop/joint_cmd` as `crb_ros_msg/msg/UpperJointData`

The `/control_mux/input/teleop/joint_cmd` topic is published by TeleopServer as joint-space position control commands. SimulatorServer accepts those commands only when teleoperation is enabled through `/motion/upper_body_debug`. It should write actuator controls and let the simulated robot follow according to its physical state, rather than directly overwriting joint state.

`/control_mux/input/teleop/joint_cmd` messages must include `name`. SimulatorServer indexes command positions by joint name and validates them against the simulator's exported `control_joint_names`. Missing names, unknown joints, duplicate names, or mismatched position length should cause the command frame to be rejected.

C02 and W1 enable `allow_partial_commands` on both ROS command interfaces.
Nonempty named subsets update only the specified joints; omitted joints retain
their last accepted target, initially seeded from measured positions. Without
an existing hold target or explicit partial-command enablement, complete frames
are required. C02's additional waist feedback is not a valid command target.

When `/motion/upper_body_debug` receives `{data: false}`, the simulator keeps the last target pose and continues physical simulation without accepting new `/control_mux/input/teleop/joint_cmd` commands.

The initial controller mode is position control. `/control_mux/input/teleop/joint_cmd.position` becomes the target joint vector. The controller writes MuJoCo actuator controls and requires robot MJCF actuators. Direct qpos overwrites are not part of the normal control path.

The controller enforces `control.max_target_jump` by rejecting excessive target jumps. This protects the simulation from a bad command frame or a joint ordering mismatch. If command input times out, the simulator holds the last accepted target and marks the command stream stale; it should not automatically return to home pose.

After scene load, this simulator publishes:

- `/joint_states`

The `/joint_states` topic provides the current simulated robot joint state for TeleopServer, ResearchTelemetryServer, or other local ROS2 consumers. Its publish rate is configured by `ros.joint_state_rate_hz` and defaults to 50 Hz.

`/joint_states` and gRPC robot state publish the exported `control_joint_names` in the same order, then append `additional_feedback_joint_names` from the robot config. The default extra joint is `waist_yaw_joint`; its position and velocity come from simulated physics. Additional feedback joints do not become control targets. Full MuJoCo joint state can be added later on a separate debug topic if needed.

The ROS2 node starts when SimulatorServer starts. It also publishes `/motion/status` as `std_msgs/msg/String` at 10 Hz (`mode: IDLE` / `mode: UPPER_BODY_DEBUG`); enabling mode requires loaded robot physics. The `/motion/upper_body_debug` service and `/control_mux/input/teleop/joint_cmd` subscriber should exist before a scene is loaded so TeleopServer can discover the simulator early. `/joint_states` publishes valid robot state after a scene has been loaded.

ROS2 is required for normal simulator operation. If ROS2 is unavailable, the simulator should fail during startup instead of silently falling back to gRPC-only mode.

The ROS bridge publishes `/research/sim/state` as versioned `simulation_state_v1` JSON in `std_msgs/String`, at a configurable 60 Hz. It includes trial ID, sequence, timestamps, object poses, contacts and task metrics. Telemetry subscribes passively and archives frames matching the active trial, filtering duplicates and late frames. Robot joints remain on JointState. A separate `/research/sim/event` publisher is not implemented; telemetry derives task-state transitions from the state samples. The simulator does not depend on telemetry acknowledgements.

Teleoperation can be enabled before Unity calls `StartTrial`. In that case, SimulatorServer accepts `/control_mux/input/teleop/joint_cmd` and drives the scene, but only frames produced after `StartTrial` are marked as active trial data.

## Robot Asset and Joint Alignment

Robot assets and control joint names must stay aligned with `xr_teleop_server_lite`.

The simulator keeps its own copy of robot assets inside this repository because TeleopServer robot assets do not define the actuator configuration needed by the simulator. TeleopServer does not care about MuJoCo actuators, so actuator edits should be made on the simulator-owned copy, not on TeleopServer's asset.

The default simulator robot asset is committed into this repository:

- `assets/robots/CASBOT02_7dof_with_Brainco/CASBOT02_ENCOS_7dof_shell_20251015.xml`

The C02 asset excludes only the left and right `wrist_yaw_link` / `wrist_roll_link`
internal contact pairs. The imported convex housing meshes overlap across the
pitch joint and otherwise prevent it from holding a valid reset pose. These
pair-specific exclusions preserve both housings' collisions with other robot
links and task objects. Joint limits, actuator gains, and teleoperation/reset
protection thresholds are unchanged. `tests/test_c02_wrist_collision.py` checks
the recorded reset-hold regression in all four task scenes and verifies external
object contact on both wrists.

The upstream reference is:

- Upstream repository: `xr_teleop_server_lite` (asset provenance only; no runtime checkout dependency)
- Simulator-owned joint snapshot: `configs/robot_c02_brainco_arms.yaml` (C02 + BrainCo + arms, exported from the teleop runtime)
- MuJoCo model: `assets/mujoco/CASBOT02_7dof_with_Brainco/CASBOT02_ENCOS_7dof_shell_20251015.xml`

SimulatorServer uses the local `control_joint_names` ordering for `/control_mux/input/teleop/joint_cmd`. `SceneConfig.robot_config.joint_names` and joint feedback both preserve that prefix and append `additional_feedback_joint_names`; scene joint limits cover the same list. C02 therefore exposes 39 scene/feedback joints while keeping 38 command targets. Startup validates control joints and actuators against the local snapshot; matching that snapshot to the selected TeleopServer assembly is an integration requirement.

The simulator-owned copy uses a fixed base for the first implementation. The original TeleopServer asset has a free base, but the `empty` task and first object tasks should not depend on humanoid balance. Non-control movable joints should get weak hold behavior so uncontrolled joints do not drift while the controlled joints follow `/control_mux/input/teleop/joint_cmd`.

## Expected Task Structure

```text
assets/
  robots/
    CASBOT02_7dof_with_Brainco/
      CASBOT02_ENCOS_7dof_shell_20251015.xml
      meshes/
  tasks/
    empty/
      scene.xml
    pick_place/
      scene.xml
    push_t/
      scene.xml
    insert_block/
      scene.xml
```

Each task adapter should eventually define:

- MJCF asset path.
- robot joint ordering.
- object IDs and semantic types.
- reset randomization rules.
- success/failure metrics.
- task events.

The `empty` task is a first-class task type for pure robot simulation. The first implementation loads the fixed-base robot asset directly and exposes the same ROS2 control/observation behavior without task objects. `assets/tasks/empty/scene.xml` is present as the future task-scene composition point, but MuJoCo include/meshdir behavior must be validated before making it the active load path. This is the preferred first integration target for validating TeleopServer `/control_mux/input/teleop/joint_cmd` to SimulatorServer actuator control.

## Task Evaluation

Task success/failure detection belongs to dm_control Task-compatible adapters, not to gRPC services, ROS2 bridge code, or generic MuJoCo runtime code.

Each task adapter should maintain a task state:

```text
not_started
running
success
failure
aborted
timeout
```

The simulation engine owns the fixed-rate loop, but task hook ordering should be
provided by dm_control `Environment.step(action)`:

```text
SimulationEngine fixed loop
CommandBuffer latest target -> action
DmControlRuntime.step(action)
dm_control Environment.step(action)
Task before_step/after_step/reward/termination
snapshot extraction
```

Task evaluation should update the latest snapshot task metrics:

- `task_state`
- `task_payload`
- success score or progress value
- distance/error to target when relevant
- elapsed task time
- time limit and remaining countdown time when the task has a timeout
- failure reason when relevant

Task state transitions should emit discrete task events into the `SimulationEngine` event queue. `StreamTaskEvents` and optional ROS2 `/research/sim/event` publishing should consume from this queue instead of generating events inside the gRPC service layer.

Example event types:

- `task_started`
- `task_success`
- `task_failure`
- `task_timeout`
- `metric_threshold`
- `contact_milestone`

Task success/failure does not directly stop physics, call `StopTrial`, stop teleoperation, or close telemetry. It only updates task state and emits events. Unity remains responsible for trial transitions after receiving task state frames or task events.

The `empty` task normally stays `running` while simulation is active and does not automatically emit success/failure. Object tasks define their own criteria, such as object-in-goal stability for `pick_place`, pose tolerance for `push_t`, or insertion depth and alignment for `insert_block`.

When SimulatorServer is active, task timeout and countdown are owned by the server-side `TaskAdapter`. Unity should not run an independent timeout clock for simulator-backed trials; it should only display the remaining time reported by `SimulationStateFrame.task_metrics.payload_json`. The payload should include:

```json
{
  "elapsed_seconds": 12.4,
  "time_limit_seconds": 60.0,
  "remaining_seconds": 47.6
}
```

On timeout, the task adapter should set a terminal task state and emit a task event with:

```text
event_type = "task_timeout"
reason = "<task_specific_timeout_reason>"
```

Unity receives this state/event and then performs the trial transition. Current HTC Research requires successful simulator load/reset and does not expose a local-only or automatic fallback experiment path. Local Unity task objectives remain in the project as retained components.

## Data Ownership

This simulator may record local debug traces later, but the canonical experiment registry belongs to `xr_research_telemetry_server`.

Simulator delivers state/events to HTC over gRPC and independently publishes `/research/sim/state` through ROS2. Telemetry passively archives matching-trial state frames and indexes task-state changes; commands and measured joint feedback remain separate streams. Offline reconstruction and research analysis belong to `xr_research_analysis`.

## Current Milestones

Completed:

1. Generate and commit Python gRPC code from `protos/research_simulation.proto`.
2. Provide a fake simulation client for load/reset/start/stream/stop smoke checks.
3. Copy the TeleopServer C02 robot asset into this repository.
4. Add simulator-owned position actuators to the copied robot MJCF.
5. Implement the `empty` robot-only task.
6. Add ROS2 bridge foundations for `/motion/upper_body_debug`, `/control_mux/input/teleop/joint_cmd`, and `/joint_states`.
7. Drive MuJoCo actuators from `/control_mux/input/teleop/joint_cmd.position` with target jump limiting.
8. Select robot MJCF assets by `LoadTask(robot_type, task_type)`.
9. Compose task scene bodies into the selected robot MJCF.
10. Populate `SceneConfig.objects` and stream object poses from MuJoCo body names.
11. Add first-pass `pick_place`, `push_t`, and `insert_block` task adapters, metrics, and task events.
12. Support dm_control viewer scene reload on gRPC `LoadTask`.
13. HTC consumes task metrics and `StreamTaskEvents`, displays server countdown, and handles terminal results with trial-ID and duplicate-completion checks.
14. Support simulator-owned C02 + BrainCo and W1 + F90 robot configurations; HTC Research task prefabs currently cover C02 + BrainCo only.

Next:

1. Tune task scene geometry through the dm_control viewer.
2. Validate the implemented [per-trial lifecycle](RESEARCH_LIFECYCLE_RECOMMENDATIONS.md) with real HTC/Teleop/Simulator services before claiming acceptance.
3. Validate the existing Unity task-state/event consumption end-to-end through the real three services.
4. Add optional ROS2 publishers for `/research/sim/state` and `/research/sim/event`.
5. Add contact extraction and semantic contact IDs.

## Future Extensions

- Optional ROS2 publishers for `/research/sim/state` and `/research/sim/event`.
- HDF5 debug traces for simulator-only inspection.
- Per-task reset distributions.
- Contact filtering and semantic contact IDs.
- Headless rendering or segmentation streams if needed later.

## Offline research analysis

Simulator owns live physics, task evaluation and asset-source metadata; Telemetry captures and archives the raw evidence. Offline audits, clock mapping, five-point correction, AOI, statistics/information theory and Rerun are maintained only in [xr_research_analysis](../../xr_research_analysis/docs/OFFLINE_ANALYSIS.md). Existing raw archives remain read-only. Physical task validation/benchmarks remain simulator development tools; they do not replace experimental-data analysis.
