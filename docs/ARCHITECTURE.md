# Architecture

## Purpose

This document records the implementation architecture and service contracts for
XR Research Simulator Server. `PROJECT_DESCRIPTION.md` gives the project-level
summary, and `EXPERIMENT_FLOW.md` gives the trial orchestration sequence. This
file focuses on code structure, module boundaries, and interfaces with Unity,
TeleopServer, TelemetryServer, and ROS2.

## Design Principle

SimulatorServer is a simulator first. gRPC is a Unity-facing binding layer, not
the owner of simulator logic.

The simulator core owns physics stepping, command application, state snapshots,
task evaluation, and event emission. Client bindings consume or update that
core through narrow interfaces.

## Code Structure

```text
src/simulator_server/
  main.py
    Process entrypoint. Loads config, validates robot assets, constructs the
    runtime, command buffer, simulation engine, ROS bridge, and gRPC service.

  services.py
    Unity gRPC binding only. Converts protobuf messages and calls
    SimulationEngine methods.

  proto_convert.py
    Conversion between protobuf messages and internal dataclasses.

  core/
    engine.py
      SimulationEngine. The only fixed-rate physics loop owner.
    events.py
      Simulator event dataclasses.

  control/
    command.py
      Joint command and command snapshot dataclasses.
    command_buffer.py
      Named joint command validation, max target jump checks, timeout/stale
      tracking, teleoperation enable state, and latest accepted target storage.

  runtime/
    base.py
      Backend-independent scene/frame/runtime dataclasses and runtime interface.
    dm_control_runtime.py
      dm_control-based runtime implementation. It loads MJCF, builds dm_control
      Physics/Environment objects, applies actions, and extracts frames.

  ros/
    bridge.py
      ROS2 service/subscriber/publisher bridge.

  robots/
    robot_config.py
      Reads the local exported robot config and `control_joint_names`.
    validation.py
      Validates simulator-owned robot XML joints and actuators.

  tasks/
    base.py
      dm_control Task-compatible adapter interface, task states, and task event
      dataclasses.
    empty.py
      Robot-only task adapter.
    registry.py
      Task adapter factory.
```

## Thread Model

```text
main asyncio/gRPC thread
  -> gRPC server
  -> SimulationEngine fixed-rate loop task

ROS2 executor thread
  -> /motion/upper_body_debug service callback
  -> /control_mux/input/teleop/joint_cmd subscriber callback
  -> /joint_states publisher timer

shared thread-safe state
  -> CommandBuffer
  -> SimulationEngine latest frame snapshot
```

ROS2 callbacks do not step physics. They update `CommandBuffer` or publish the
latest engine snapshot. MuJoCo stepping is requested only by `SimulationEngine`.

## SimulationEngine

`SimulationEngine` is the only owner of:

- the fixed-rate physics loop
- active runtime
- active task adapter
- active trial ID attribution
- latest simulation frame snapshot
- task event queue

`StartTrial` and `StopTrial` do not start or stop physics. They only set or clear
active trial attribution. Physics runs after scene load and gRPC state streams
read the latest frame.

## Physics Clock

`simulation.timestep` is applied to `physics.model.opt.timestep` before creating
the dm_control Environment. Each engine step advances one configured timestep
(`n_sub_steps=1`). A positive `physics_rate_hz` must be its reciprocal; 0 uses
timestep as the scheduling period. This prevents accidental slow-motion from
inconsistent configuration or an MJCF default timestep.

The headless loop uses monotonic deadlines, accounting for physics work and
sleep overshoot. Long missed schedules are rebased while still yielding to
RPCs and cancellation, so a scene-load stall does not cause an unbounded
catch-up burst. Sustained overload can still reduce real-time speed. Viewer
mode uses dm_control's own clock with the same configured timestep.

## CommandBuffer

`CommandBuffer` is independent from ROS2 and MuJoCo. It owns command semantics:

- `/control_mux/input/teleop/joint_cmd` must include joint names.
- command names are validated against the exported `control_joint_names`.
- empty, duplicate, unknown, non-finite, or mismatched name/position frames are rejected.
- named subsets require `allow_partial_commands` and an existing hold target; otherwise missing joints are rejected.
- large target jumps are rejected using `control.max_target_jump`.
- command timeout marks the stream stale but holds the last accepted target.
- commands are accepted only when teleoperation is enabled.

The engine reads the latest accepted target and passes it to runtime actuator
control during each physics step.

## dm_control Environment Boundary

SimulatorServer should use dm_control's native `Environment` and `Task`
architecture as the simulator primitive.

`SimulationEngine` remains the only application-level loop owner, but each loop
iteration should advance simulation through a dm_control environment step:

```text
command_buffer.latest_target()
  -> action vector
  -> dm_control Environment.step(action)
  -> dm_control Task hooks
  -> latest simulator frame
```

This keeps dm_control responsible for task hook ordering, action application,
observation/reward/termination semantics, and episode initialization, while the
server still owns gRPC/ROS integration, trial attribution, stream snapshots, and
event queues.

`DmControlRuntime` is backend-specific. It should not create service threads or
own the fixed loop.

Runtime responsibilities:

- load MJCF task/robot scene
- construct dm_control `Physics`, `Task`, and `Environment`
- reset the environment when a scene/trial reset is requested
- convert the latest joint target into the environment action vector
- step the environment once when called by the engine
- extract robot joint state, object poses, contacts, and task-facing frame data

Direct native MuJoCo stepping is intentionally not a supported runtime path.
Dependency incompatibilities should fail clearly instead of creating a second
task hook and visualization path.

## Visualization

The debug visualization path should use dm_control's viewer directly:

```text
simulator-server --viewer --viewer-task empty
  -> start normal gRPC/ROS server
  -> load DmControlRuntime
  -> construct dm_control Environment
  -> dm_control.viewer.launch(engine-backed environment proxy)
```

The default `--viewer` mode keeps the server online and lets dm_control viewer
drive the same `Environment` owned by `SimulationEngine`. The headless
fixed-rate driver is not started in viewer mode, so there is still only one
physics loop owner. ROS2 continues to update `CommandBuffer`, and the viewer
policy reads the latest command target from that buffer before each viewer step.

`--viewer-only` launches only the viewer and does not start gRPC, ROS2, or the
`SimulationEngine` fixed loop.

## TaskAdapter

Task-specific behavior belongs in dm_control Task-compatible adapters, not in
gRPC, ROS2, or generic runtime code.

Task-specific success/failure rules are documented in [Research Task Specifications](TASKS.md).

Task adapters subclass dm_control's task abstraction and own:

- scene selection
- reset randomization
- object metadata
- task metrics
- success/failure/timeout evaluation
- task event emission
- dm_control hooks such as `initialize_episode`, `before_step`, `after_step`,
  `get_observation`, `get_reward`, and `get_termination`

Standard task states:

```text
not_started
running
success
failure
aborted
timeout
```

The engine should not manually reproduce dm_control's hook sequence. The target
loop is:

```text
SimulationEngine fixed loop
  -> read CommandBuffer
  -> runtime.step(action)
  -> dm_control Environment.step(action)
  -> dm_control Task hooks
  -> extract frame and task metrics
```

Success/failure updates `task_state` and `task_payload`, and state transitions
emit events into the engine event queue. The simulator does not automatically
stop physics, teleoperation, telemetry, or the trial. Unity decides trial
transitions after receiving task state frames or events.

## Robot Assets

SimulatorServer owns robot asset copies keyed by `robot_type`. The current
configured default is:

```text
assets/robots/CASBOT02_7dof_with_Brainco/
  CASBOT02_ENCOS_7dof_shell_20251015.xml
  meshes/
```

The upstream reference is `xr_teleop_server_lite/assets/mujoco/`, recorded only
as provenance comments in the local robot files. Runtime configuration has no
TeleopServer checkout path or external file lookup.

The simulator-owned copy intentionally differs from TeleopServer assets:

- base is fixed for first-stage robot/task simulation
- position actuators are added for the exported `control_joint_names`

TeleopServer does not need MuJoCo actuators, so actuator edits should stay in
the simulator-owned copy. `scripts/patch_robot_actuators.py` can regenerate the
position actuator block from the local robot config.

Pass the local snapshot with `--robot-config configs/robot_c02_brainco_arms.yaml`
and the local model with `--robot-xml` when using this script.

`LoadTask(robot_type, task_type)` selects the robot MJCF from
`AppConfig.robot_assets[robot_type]`. Unknown robot types fail the load request
instead of silently using the default C02 asset. Object task scenes are composed
into the selected robot MJCF before `dm_control` loading.

The YAML entry point lists `robots.default` and `robots.configs`; each robot
file owns its asset, joint contract, initial pose, and feedback topic mapping.
`robots.default` becomes `AppConfig.default_robot_type`; the catalog is the
single source for model selection, including viewer startup. Robot configuration
is read by `robots/robot_config.py` with a fixed `control_joint_names` field.
Startup validates each asset against its own control list. Runtime load selects
that list and pose, and the engine reconfigures the existing command buffer
under the scene lock so ROS callbacks retain the same buffer object.

## Empty Task

`empty` is a first-class task for pure robot simulation and ROS2 command
integration testing.

Current active load path:

```text
assets/robots/CASBOT02_7dof_with_Brainco/CASBOT02_ENCOS_7dof_shell_20251015.xml
```

Future task-scene composition point:

```text
assets/tasks/empty/scene.xml
```

The scene file exists, but MuJoCo include/meshdir behavior still needs validation
before it becomes the active load path.

## Unity gRPC Contract

Unity calls `ResearchSimulationService` on port `50062`.

Supported methods:

- `LoadTask(robot_type, task_type)`
- `ResetTrial(trial_context, random_seed)`
- `StartTrial(trial_id)`
- `StopTrial(trial_id, reason)`
- `StreamSimulationState(trial_id, target_rate_hz, include_*)`
- `StreamTaskEvents(trial_id)`

Contract rules:

- gRPC methods must not own ROS2 subscriptions or MuJoCo stepping.
- `StartTrial` marks active trial attribution only.
- `StopTrial` clears active trial attribution only.
- `StreamSimulationState` reads latest engine frames.
- `StreamTaskEvents` drains events emitted by task adapters.
- If a task reports success/failure, Unity decides whether to stop trial,
  teleoperation, and telemetry.

## TeleopServer ROS2 Contract

TeleopServer interacts with SimulatorServer through ROS2:

```text
TeleopServer -> SimulatorServer:
  /motion/upper_body_debug  std_srvs/srv/SetBool
  /control_mux/input/teleop/joint_cmd  crb_ros_msg/msg/UpperJointData
  /switch_teleoperation    std_srvs/srv/SetBool
  /joint_data              sensor_msgs/msg/JointState

SimulatorServer -> ROS2:
  /joint_states          sensor_msgs/JointState
```

`/motion/upper_body_debug`:

- `{data: true}` enables acceptance of `/control_mux/input/teleop/joint_cmd`.
- `{data: false}` disables new command acceptance.
- disabling teleoperation holds the last accepted target and continues physics.

`/control_mux/input/teleop/joint_cmd`:

- must include `name`
- `position` is joint-space position target
- names are indexed against the exported `control_joint_names`
- empty, unknown, duplicate, non-finite, mismatched-length, or large-jump commands are rejected
- named subsets preserve omitted targets when the robot enables `allow_partial_commands` and a hold target exists

`/joint_states`:

- publishes TeleopServer control joints followed by `additional_feedback_joint_names`
- preserves `control_joint_names` order, then appends configured feedback joints
- includes measured `waist_yaw_joint` position and velocity by default; gRPC robot state uses the same list
- `SceneConfig.robot_config.joint_names` and joint limits describe the same full feedback list as gRPC robot state (39 joints on C02)
- command validation, command buffer holds, and control actuators still use only `control_joint_names` (38 joints on C02)
- default rate is `ros.joint_state_rate_hz`, currently 50 Hz
- publishes valid robot state after scene load

The `joint_base` command type is `crb_ros_msg/msg/UpperJointData`, matching
TeleopServer's `upper_body_joint_position` profile. The `fake_joints` interface
accepts `sensor_msgs/msg/JointState` on `/joint_data`, matching the current `RL`
branch C02 `joint_base_fake_joints` profile. Both interfaces exist concurrently
and use the same `CommandBuffer`; use one teleop transport at a time.
`/switch_teleoperation` is an alias for the same enable/disable operation and
publishes the same motion status. Both services require loaded physics to enable.

Fake-joints frames are checked for matching lengths, duplicate names, and
finite positions before removing `ros.fake_base_joint_names` for the fixed
base. Remaining names and positions pass through normal control-joint
validation. The default ignored names are `linear`, `linear_y`, `angular`,
`linear_scale`, and `angular_scale`; none may collide with a control joint.
Additional endpoints are configured by `ros.fake_joint_data_topic` and
`ros.fake_teleoperation_switch_service`.

Only named position targets drive the actuators; trajectory timing and
vel_scale are not modeled. This fixed-base stage does not consume
`/control_mux/input/teleop/cmd_vel` or move the base from pseudo-joints.

`/motion/status` publishes `std_msgs/msg/String` at 10 Hz and on mode changes.
Its bounded `mode:` field is `UPPER_BODY_DEBUG` when enabled, otherwise `IDLE`.
Mode entry requires loaded robot physics. The service and periodic status are
both required for TeleopServer's mode entry and exit confirmation.

Supported assemblies are C02 + BrainCo + arms (38 control joints) and
W1 + F90 + arms (20 control joints). Their local `configs/robot_*.yaml` files
snapshot the teleop runtime joint maps. Both enable `allow_partial_commands`
for acquisition, reset/stop and headless control. Omitted joints hold their
previous target, seeded from measured positions when control is enabled.
Both ROS interfaces share this policy. Empty, base-only, unknown, duplicate,
non-finite and excessive-jump commands remain invalid; C02 waist yaw is
feedback-only and cannot be commanded. Configurations without partial commands
enabled still require complete frames.

Robot `joint_state_topics` adds measured feedback publishers alongside
`/joint_states`. Both robots publish aggregated `/joint_state`. W1 additionally
publishes `/robot/left/joint_states` and `/robot/right/joint_states` for Teleop
Lite's `articulated_w1_joint_states` profile. Each split packet contains exactly
seven arm joints; head, waist, lift, and gripper channels remain on the aggregated
topics. All packets use one physics snapshot and timestamp. Robot type and
joint feedback are read together under the engine lock; after a scene switch,
publishers only emit feedback for the current robot.

W1's model uses teleop names for the primary lift and gripper drivers, while
preserving the source lift and four-bar equality constraints. Initial positions
include passive linkage coordinates so load/reset starts with satisfied
constraints. Source lift and waist limits remain in effect (0.48 m / 0.34 rad).

Loading, trial reset, and viewer reset require disabled teleoperation;
they clear old commands and seed both actuator hold and jump checks from the
reset measured pose. Mode re-entry also seeds from measured pose. Physics
continues while control is stopped or a command is stale.

## TelemetryServer Contract

TelemetryServer remains passive.

SimulatorServer may publish:

```text
/research/sim/state
/research/sim/event
```

TelemetryServer may subscribe and assign samples/events to its active trial
window. SimulatorServer does not call TelemetryServer, wait for telemetry
acknowledgement, or require telemetry to be online.

If simulator ROS2 observation messages do not carry `trial_id`, TelemetryServer
owns attribution to the active trial window opened by Unity.

## Startup Validation and Failure Policy

Startup should fail for:

- ROS2 unavailable when `ros.require_ros` is true
- TeleopServer robot config path missing
- missing or invalid `control_joint_names`
- simulator robot asset path missing
- simulator robot XML missing control joints
- simulator robot XML missing required actuators

Task scene missing should be reported through `LoadTask` failure unless it is a
configured default scene required at startup.

## Known Limitations

- `assets/tasks/empty/scene.xml` is not the active load path yet because MuJoCo
  include/meshdir behavior needs more validation.
- `RosBridge` currently publishes `/joint_states` but does not publish optional
  `/research/sim/state` or `/research/sim/event`.
- contacts are not implemented yet.
- weak hold behavior for non-control joints is documented but not implemented.
