# Experiment Architecture and Call Flow

## Purpose

This document defines the target experiment orchestration flow for the XR research system.

For implementation structure and service contracts, see [Architecture](ARCHITECTURE.md).

The current design treats one Research Trial as one complete teleoperation lifecycle on the TeleopServer:

```text
StartTeleop -> SyncRobot -> StartControl -> StopControl -> StopTeleop
```

An Experiment Session contains multiple Research Trials. Therefore, TeleopServer must not be started once for the whole session and stopped only at the end. It should be started and stopped once per trial by the Unity client.

## System Roles

### Unity Client

Unity is the orchestration client. It owns the experiment UI, subject/session/trial queue, and trial state transitions.

Unity calls:

- `TeleopService` on TeleopServer for teleoperation.
- `ResearchTelemetryService` on ResearchTelemetryServer for trial metadata, eye tracking, and interaction events.
- `ResearchSimulationService` on SimulatorServer for server-side simulation.

The gRPC APIs are client bindings for Unity orchestration. They should not contain simulator-specific business logic. Simulator behavior should live in runtime, ROS2, control, task, and physics modules first, then be exposed through gRPC when Unity needs to load, reset, start, stop, or stream state.

### TeleopServer

TeleopServer owns teleoperation execution. It does not need to know the Research Trial ID.

For research mode, the Unity client maps each Research Trial to one TeleopServer lifecycle:

```text
StartTeleop
SyncRobot
StartControl
StopControl
StopTeleop
```

TeleopServer acts as a ROS2 service client and calls the simulator teleoperation switch service before publishing teleoperation command data:

- `/motion/upper_body_debug` as `std_srvs/srv/SetBool`
- `{data: true}` starts teleoperation.
- `{data: false}` stops teleoperation.

TeleopServer may publish ROS2 topics for simulator control and passive recording:

- `/control_mux/input/teleop/joint_cmd` as `crb_ros_msg/msg/UpperJointData`
- `/orig_command` as `geometry_msgs/PoseArray`

`/control_mux/input/teleop/joint_cmd` is joint-space position command data. SimulatorServer consumes it by writing actuator controls and letting the robot follow according to physical state. These publishers must be fire-and-forget and must not depend on ResearchTelemetryServer being online.

### ResearchTelemetryServer

ResearchTelemetryServer is a passive recorder and trial data registry.

It receives Unity gRPC calls:

- `RegisterTrialContext`
- `SendEyeSamples`
- `SendInteractionEvent`
- `EndTrial`

It also subscribes to local ROS2 topics. It does not publish ROS2 topics.

The first implementation allows only one global active trial. If ROS2 messages do not contain `trial_id`, ResearchTelemetryServer assigns them to the active trial opened by `RegisterTrialContext` and closed by `EndTrial`.

### SimulatorServer

SimulatorServer owns server-side task simulation.

It receives Unity gRPC calls:

- `LoadTask`
- `ResetTrial`
- `StartTrial`
- `StopTrial`
- `StreamSimulationState`
- `StreamTaskEvents`

These calls should map into simulator runtime methods. The gRPC service layer should not own ROS2 subscriptions, actuator policy, target filtering, task logic, or MuJoCo stepping decisions.

SimulatorServer runs its own fixed-rate physics loop. `SimulationEngine` is the single owner of that loop, the active runtime, the active task adapter, latest state snapshot, active trial attribution, and task event queue. `StartTrial` and `StopTrial` mark trial attribution and Unity lifecycle state; they do not start or stop physics stepping. gRPC state streams read the latest simulation frame.

After scene load, it publishes:

- `/joint_states` as `sensor_msgs/JointState`

The `/joint_states` publish rate is configured by `ros.joint_state_rate_hz`; the default is 50 Hz.

The ROS node exposes before scene load (enabling requires loaded physics):

- `/motion/upper_body_debug` as `std_srvs/srv/SetBool`

During teleoperation, it subscribes to:

- `/control_mux/input/teleop/joint_cmd` as `crb_ros_msg/msg/UpperJointData`

`/control_mux/input/teleop/joint_cmd` must include joint names. SimulatorServer indexes positions by name and validates the command against the exported `control_joint_names`.

It may optionally publish ROS2 observation topics:

- `/research/sim/state`
- `/research/sim/event`

SimulatorServer requires ROS2 for normal operation. If ROS2 is unavailable, startup should fail instead of silently entering a gRPC-only simulator mode.

SimulatorServer must not depend on ResearchTelemetryServer being online. It can run with placeholder or reset state before `/control_mux/input/teleop/joint_cmd` arrives, then apply incoming joint data once TeleopServer enables teleoperation and begins publishing.

When `/motion/upper_body_debug` is set to `false`, SimulatorServer holds the last commanded target and continues physical simulation without accepting new `/control_mux/input/teleop/joint_cmd`.

If `/control_mux/input/teleop/joint_cmd` times out, SimulatorServer holds the last accepted target and marks the command stream stale. It should not automatically return the robot to home pose.

`/joint_states` and gRPC robot state publish control joints in `control_joint_names` order, followed by `additional_feedback_joint_names` from the robot config (currently `waist_yaw_joint`). Additional feedback joints report measured position and velocity and do not change command validation or `SceneConfig.robot_config.joint_names`.

Robot joint names must match TeleopServer's robot config, using the simulator-owned `configs/robot_c02_brainco_arms.yaml`, exported from TeleopServer `RobotRuntimeSpec.final_joint_names`. Robot assets start as copies of TeleopServer's MuJoCo assets, then the simulator-owned copy adds position actuators because TeleopServer does not need actuator definitions. These assets are committed into this repository.

The simulator also publishes `/motion/status` as `std_msgs/msg/String`, at
10 Hz and on service changes. `mode: UPPER_BODY_DEBUG` confirms entry and
`mode: IDLE` confirms exit. TeleopServer requires both the SetBool result and
mode feedback for the `joint_base` / `upper_body_joint_position` profile.
Set TeleopServer `teleop.is_debug: false`.

The simulator also exposes `/switch_teleoperation` (SetBool) and `/joint_data`
(`sensor_msgs/msg/JointState`) for `fake_joints`. This matches the current
TeleopServer `RL` branch C02 `joint_base_fake_joints` selection without editing
its profile. Substitute these endpoints in the `joint_base` flow below;
both services share enable state, both topics use the same command buffer,
and `/joint_states` feedback and scene-reset requirements are unchanged.
Use one transport at a time. Fixed-base simulation validates then ignores
configured base pseudo-joints from `/joint_data`; other unknown joints are
rejected. It consumes joint targets directly and does not implement control_mux
arbitration or base Twist motion. See [the ROS contract](ARCHITECTURE.md#teleopserver-ros2-contract)
for endpoint and pseudo-joint configuration.

The first simulator task should be `empty`, a robot-only task that loads no task objects. It uses a fixed-base robot scene and is the first integration target for ROS2 `/control_mux/input/teleop/joint_cmd` to actuator control.

Task-specific behavior should be implemented through dm_control Task-compatible `TaskAdapter` objects. A task adapter owns scene selection, reset randomization, object metadata, task metrics, task events, and dm_control hooks such as `initialize_episode`, `before_step`, `after_step`, `get_observation`, `get_reward`, and `get_termination`. `empty` is the minimal adapter and should still follow this shape.

Task success/failure evaluation is part of `TaskAdapter`. During each simulation loop, `SimulationEngine` reads the latest command target and asks `DmControlRuntime` to step its dm_control `Environment`. The environment owns the task hook order, and the adapter updates `task_state`, `task_payload`, and task events from that lifecycle. Standard task states are:

```text
not_started
running
success
failure
aborted
timeout
```

Success/failure transitions emit events into the `SimulationEngine` event queue, such as `task_success`, `task_failure`, or `task_timeout`. `StreamTaskEvents` and optional ROS2 `/research/sim/event` consume from that queue.

Task success/failure does not automatically stop physics, call `StopTrial`, stop teleoperation, or close telemetry. Unity receives the event/state update and remains responsible for trial transitions.

The first control policy is position actuator control:

```text
/control_mux/input/teleop/joint_cmd.position -> target_qpos
joint names -> control_joint_names indexing
target_qpos -> target jump filter
target_qpos -> MuJoCo actuator controls
physics step -> /joint_states and gRPC frames
```

The controller should enforce `control.max_target_jump` so a bad command frame cannot produce an unsafe discontinuity.

Actuators should be added for the exported `control_joint_names`. Movable joints outside that control set should use weak hold behavior so they do not drift during fixed-base robot simulation.

`CommandBuffer` should be a separate control-layer object. ROS2 callbacks submit named joint commands to it; the buffer validates names, lengths, duplicates, target jumps, timeout/staleness, and stores the latest accepted target. The simulation engine reads from the command buffer during each physics step.

The recommended thread model is:

```text
main asyncio/gRPC thread
ROS2 executor thread
shared command buffer protected by runtime synchronization
```

ROS2 callbacks update the latest accepted command and teleoperation state. They do not step MuJoCo physics directly.

The ROS2 node starts at SimulatorServer startup. `/motion/upper_body_debug` and `/control_mux/input/teleop/joint_cmd` exist before scene load; `/joint_states` publishes valid robot state after scene load.

## High-Level Topology

```text
Unity Client
  -> TeleopServer              gRPC :50051
  -> ResearchTelemetryServer   gRPC :50061
  -> SimulatorServer           gRPC :50062

TeleopServer
  -> ROS2 service call /motion/upper_body_debug on SimulatorServer
  -> ROS2 publish /control_mux/input/teleop/joint_cmd and /orig_command

SimulatorServer
  <- ROS2 service /motion/upper_body_debug
  <- ROS2 subscribe /control_mux/input/teleop/joint_cmd with named position commands
  -> ROS2 publish /joint_states for control joints plus additional feedback joints
  -> optional ROS2 publish simulator state/event topics

ResearchTelemetryServer
  <- ROS2 subscribe only
```

The servers do not call each other directly. Unity controls the high-level flow.

## Experiment Session vs Trial

### Experiment Session

An Experiment Session is a Unity-level concept. It includes:

- subject metadata
- selected robot
- selected control mode
- randomized trial queue
- multiple Research Trials

The TeleopServer does not own the session.

### Research Trial

A Research Trial is one complete experimental attempt.

It includes:

- one `TrialContext`
- one active telemetry recording window
- one simulator trial lifecycle if SimulatorServer is enabled
- one teleop lifecycle on TeleopServer

The intended mapping is:

```text
Research Trial
  = Telemetry RegisterTrialContext / EndTrial window
  = TeleopServer StartTeleop / StopTeleop window
  = SimulatorServer StartTrial / StopTrial window
```

## Target Call Flow

### 1. Connect

Unity discovers and connects to the services.

```text
Unity -> TeleopServer:
  Create gRPC client
  GetServerInfo

Unity -> ResearchTelemetryServer:
  Create gRPC client

Unity -> SimulatorServer:
  Create gRPC client
  If unavailable, use Unity local visual sync fallback
```

No trial is active in this phase.

### 2. Initialize Session

Unity collects subject metadata, robot selection, and control mode.

```text
Unity:
  ConfigureSession(subject_metadata, robot_id, control_mode)
  InitializeSession(robot_type)
  Generate randomized trial queue
```

No service call is required in this phase.

### 3. Prepare Trial

Unity prepares the next trial locally.

```text
Unity:
  PrepareNextTrial(robot_type)
  Load task prefab
  Apply spatial condition
  Bind task objective
```

If SimulatorServer is connected:

```text
Unity -> SimulatorServer:
  LoadTask(robot_type, task_type)
  ResetTrial(trial_context, random_seed)

SimulatorServer -> Unity:
  SceneConfig
```

Unity applies `SceneConfig` to robot config consumers and trackable objects.

After scene load, SimulatorServer starts publishing `/joint_states` so TeleopServer, ResearchTelemetryServer, or other local ROS2 consumers can observe the simulated robot state.

The simulator may already accept ROS2 teleoperation switching and `/control_mux/input/teleop/joint_cmd` after scene load, even before Unity calls `StartTrial`. Before `StartTrial`, those inputs drive the scene only; they are not marked as active trial data.

No TeleopServer `StartTeleop` call should happen in this phase.

If `task_type` is `empty`, SimulatorServer loads the fixed-base simulator robot asset directly in the first implementation. `assets/tasks/empty/scene.xml` remains the future task-scene composition point once MuJoCo include/meshdir behavior is validated. This mode is valid for pure robot simulation and does not require task objects.

### 4. Ready / Launch UI

Unity prepares input devices and moves the UI into a ready state.

```text
Unity:
  teleopInputBus.Start(...)
  Show trial-ready UI
```

This is not a TeleopServer lifecycle start. It is only local Unity preparation.

### 5. Start Research Trial

When the user starts the trial, Unity opens the trial recording window first.

```text
Unity -> ResearchTelemetryServer:
  RegisterTrialContext(trial_context)
```

If registration succeeds, Unity starts teleoperation for this trial:

```text
Unity -> TeleopServer:
  StartTeleop(robot_id, client_id, assembly, control, options, robot_revision, client_inputs)

TeleopServer -> Unity:
  session_id + resolved configuration + RobotConfig
  media + session capabilities

TeleopServer -> ROS2:
  call /motion/upper_body_debug std_srvs/srv/SetBool "{data: true}"
```

Unity compares returned `RobotConfig.joint_name` with the simulator scene joint
map. Use C02 + BrainCo + arms for the initial supported simulation. Keep this
teleop `session_id` separate from the experiment session ID. Lifecycle requests
carry the teleop `session_id` and owning `client_id`.

Then Unity starts simulation runtime if available:

```text
Unity -> SimulatorServer:
  StartTrial(trial_id)
  StreamSimulationState(trial_id, target_rate_hz)
```

`StartTrial` does not begin physics stepping. The simulator physics loop should already be running after scene load; `StartTrial` only marks frames as belonging to the active trial.

Finally Unity starts command streaming:

```text
Unity -> TeleopServer:
  SyncRobot(stream SyncRobotRequest(session_id, command)) -> stream RobotState
```

Keep sending fresh commands, with increasing command sequence and the selected
capability's per-frame `arm_length_m` in meters. Wait for measured joint
feedback, then call `StartControl(session_id, client_id)`. A successful result
starts acquisition; it does not guarantee TRACKING yet. The simulator physics
loop and `/joint_states` already run before this call. Optional measured and
diagnostics streams are opened only if advertised by StartTeleop.

At this point the trial is running.

### 6. Trial Running

Active data flows:

```text
Unity -> ResearchTelemetryServer:
  SendEyeSamples(stream EyeSample)
  SendInteractionEvent(InteractionEvent)

Unity -> TeleopServer:
  SyncRobot(stream SyncRobotRequest(session_id, command)) -> stream RobotState

SimulatorServer -> Unity:
  StreamSimulationState(stream SimulationStateFrame)
  StreamTaskEvents(stream TaskEvent)

TeleopServer -> ROS2:
  /control_mux/input/teleop/joint_cmd
  /orig_command

SimulatorServer <- ROS2:
  /control_mux/input/teleop/joint_cmd named position commands drive actuator control

SimulatorServer -> ROS2:
  /joint_states for control joints plus additional feedback joints at configured rate, default 50 Hz
  /research/sim/state
  /research/sim/event

ResearchTelemetryServer <- ROS2:
  Subscribe and write samples into the active trial
```

ResearchTelemetryServer must not block teleop or simulator loops.
ROS2 samples received outside an active trial are ignored with logging.

### 7. Complete / Fail / Abort Trial

When the trial ends, Unity stops active runtime streams and then closes the telemetry window.

Recommended order:

```text
Unity -> TeleopServer:
  StopControl(session_id, client_id)
  StopSyncRobot locally
  StopTeleop(session_id, client_id)

TeleopServer -> ROS2:
  call /motion/upper_body_debug std_srvs/srv/SetBool "{data: false}"

Unity -> SimulatorServer:
  StopStateStream locally
  StopTrial(trial_id, reason)

Unity -> ResearchTelemetryServer:
  EndTrial(trial_id, result, note)
```

After `EndTrial`, ResearchTelemetryServer closes the active trial and writes summary/manifest files.

Wait for successful StopTeleop before ResetTrial or LoadTask for the next
trial. The simulator rejects scene resets while teleoperation mode is enabled.
Successful scene/viewer resets discard old targets and timestamps and seed a
hold from the reset measured pose.

Unity then prepares the next trial if the session is not finished.

### 8. Session Finish / Disconnect

When all trials are completed or the operator disconnects:

```text
Unity:
  Stop any active SyncRobot stream
  Stop any active Simulator state stream
  StopTeleop if a teleop lifecycle is active
  Close Teleop gRPC channel
  Close Telemetry gRPC channel
  Close Simulator gRPC channel
```

This is the only phase where the Teleop gRPC channel should be closed. Per-trial `StopTeleop` should stop the teleop lifecycle but should not destroy the reusable gRPC client.

## Failure Handling

### Telemetry Registration Fails

If `RegisterTrialContext` fails:

- do not call `StartTeleop`
- do not call `StartTrial`
- keep the trial in prepared or failed state

### StartTeleop Fails

If `StartTeleop` fails after telemetry registration:

```text
Unity -> ResearchTelemetryServer:
  EndTrial(result="aborted", note="start_teleop_failed")
```

Do not start `SyncRobot`.

### Simulator Start Fails

If `StartTrial` fails:

- stop/close simulator stream if any
- fallback to Unity visual sync if appropriate
- continue or abort according to experiment policy

### Unity Disconnects Before EndTrial

ResearchTelemetryServer should eventually mark the trial as `interrupted`.

## Client Refactor Implications

The current Unity client starts TeleopServer during Launch and stops it near session disconnect. That behavior should change.

Target changes:

1. `Launch` should not call `StartTeleop`.
2. `Start` calls `RegisterTrialContext`, `StartTeleop`, `StartTrial`, and starts `SyncRobot`; once fresh input and measured joints are available, it explicitly calls `StartControl`.
3. Trial finish/abort calls `StopControl`, closes `SyncRobot`, calls `StopTeleop`, `StopTrial`, then `EndTrial`.
4. `XrTeleopConnection.StopTeleop()` should stop the teleop lifecycle without nulling the gRPC client.
5. Closing the gRPC channel should be reserved for full disconnect/session shutdown.

## Design Rule

One Research Trial equals one TeleopServer teleop lifecycle.

```text
Experiment Session
  Trial 1: StartTeleop -> SyncRobot -> StopTeleop
  Trial 2: StartTeleop -> SyncRobot -> StopTeleop
  Trial 3: StartTeleop -> SyncRobot -> StopTeleop
```

This keeps telemetry attribution, ROS2 passive recording, simulator state, and teleop command/state boundaries aligned.
