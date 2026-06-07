# XR Research Simulator Server

Independent server-side simulator for XR teleoperation research, built around `dm_control` and MuJoCo.

This project is a simulator first, with Unity service bindings layered on top. It is intentionally separate from the existing teleoperation server and the telemetry server. Its job is to own server-side task simulation, follow ROS2 joint-space position commands from TeleopServer, and stream simulation state to Unity through `ResearchSimulationService`. Optional research logging data can be exposed as ROS2 topics for passive subscription by the telemetry server.

See [Architecture](docs/ARCHITECTURE.md) for code structure, runtime ownership, and contracts with Unity, TeleopServer, TelemetryServer, and ROS2. See [Research Task Specifications](docs/TASKS.md) for task-specific success/failure rules.

## Responsibilities

- Load task scenes requested by Unity through `LoadTask`.
- Reset trial-specific simulation state through `ResetTrial`.
- Mark active trial attribution through `StartTrial` and `StopTrial`.
- Stream robot joint state, object poses, contacts, and task metrics through `StreamSimulationState`.
- Stream task-level events through `StreamTaskEvents`.
- Host task adapters implemented on top of `dm_control`.
- Subscribe to TeleopServer `/joint_data` position commands and apply them through actuator control.
- Publish `/joint_states` after scene load at the configured rate.
- Provide an `empty` robot-only task for pure robot simulation.
- Run simulation from an internal fixed-rate physics loop rather than from gRPC streams.
- Keep robot/task simulation independent from the teleop server.
- Optionally publish simulator state or task events as ROS2 topics for passive recording.

## Non-Responsibilities

- It does not control the physical robot.
- It does not own experiment metadata or eye tracking records.
- It does not replace the telemetry server.
- It does not start or stop the teleop server.
- It does not proxy Unity commands to the teleop server.
- It does not require the telemetry server to be online.
- It does not subscribe to telemetry server topics.

## Runtime Topology

```text
Unity XR App
  -> xr_teleop_server_lite              :50051  TeleopService
  -> xr_research_telemetry_server       :50061  ResearchTelemetryService
  -> xr_research_simulator_server       :50062  ResearchSimulationService

xr_teleop_server_lite         -> ROS2 publish command/state/processing topics
xr_teleop_server_lite         -> ROS2 call /switch_teleoperation on simulator
xr_research_simulator_server  <- ROS2 subscribe /joint_data
xr_research_simulator_server  -> ROS2 publish /joint_states
xr_research_simulator_server  -> optional ROS2 publish sim state/event topics
xr_research_telemetry_server  <- ROS2 subscribe only
```

## ROS2 Integration Principle

Unity remains the orchestration client. It calls this simulator through gRPC to load, reset, start, stop, and stream simulation state. gRPC handlers are bindings for Unity, not the home for simulator behavior. Runtime, ROS2 control, task stepping, and physics logic should live below the gRPC service layer.

The existing teleop server already uses ROS2 to control the real robot or simulation backend. This simulator follows the same local-PC ROS2 convention:

- Expose `/switch_teleoperation` as `std_srvs/srv/SetBool`.
- Accept named `/joint_data` joint-space position commands only when teleoperation is enabled.
- Write actuator controls so the simulated robot follows according to physical state.
- Hold the last target and continue physical simulation when teleoperation is disabled.
- Hold the last accepted target on command timeout.
- Enforce `control.max_target_jump` to protect against sudden command discontinuities.
- Publish `/joint_states` for TeleopServer control joints only after scene load. The default publish rate is 50 Hz and is configured by `ros.joint_state_rate_hz`.
- Start the ROS2 node when SimulatorServer starts so `/switch_teleoperation` can be discovered before scene load.
- Require ROS2 for normal startup. If ROS2 is unavailable, startup should fail.

- Publish `/research/sim/state` when simulator state should be recorded outside the gRPC stream.
- Publish `/research/sim/event` for task success, failure, contact milestones, reset metadata, or other discrete task events.

These topics are optional and best treated as fire-and-forget data taps. The simulator must continue running even when no ROS2 subscriber is present. The telemetry server is the passive subscriber and owns attribution to the active trial.

## Robot Asset Alignment

Robot assets and joint names should stay aligned with TeleopServer, but the simulator owns its local asset copy because it needs actuator definitions that TeleopServer does not use.

Simulator-owned default robot asset:

```text
assets/robots/CASBOT02_7dof_with_Brainco/CASBOT02_ENCOS_7dof_shell_20251015.xml
```

Upstream TeleopServer reference:

```text
TeleopServer root:
  /home/robbie/projects/xr_teleop_server_lite

Default robot config:
  configs/c02_7dof_with_hands_controller.yaml

Default MuJoCo model:
  assets/mujoco/CASBOT02_7dof_with_Brainco/CASBOT02_ENCOS_7dof_shell_20251015.xml
```

SimulatorServer should use TeleopServer's `control_joint_names` ordering for `/joint_data`, `/joint_states`, and `SceneConfig.robot_config.joint_names`. A mismatch should be treated as a configuration error.

`LoadTask(robot_type, task_type)` selects the robot MJCF from
`robot_assets[robot_type]` in `configs/simulator_server.yaml`. The legacy
`robot_asset` block is retained as the default robot asset and is also
registered under its configured `robot_type`.

The simulator-owned robot copy uses a fixed base for the first implementation. Position actuators should be added for `control_joint_names`; other movable joints should use weak hold behavior.

The `empty` task loads the robot asset selected by `robot_type` directly. Object
tasks compose their task bodies into the selected robot MJCF before loading.
Use `empty` first to validate ROS2 `/joint_data` to MuJoCo actuator control
before adding object tasks such as `pick_place`.

## Internal Architecture

Keep simulator behavior below the gRPC layer:

```text
services.py    Unity gRPC binding and protobuf conversion
core/          SimulationEngine loop, snapshots, trial attribution, events
runtime/       backend load/reset/single-step/state extraction
ros/           ROS2 service, subscribers, and publishers
control/       independent CommandBuffer and actuator policy
robots/        Teleop config, joint ordering, asset/actuator validation
tasks/         TaskAdapter registry, step hooks, task-specific scene logic
```

The intended thread model is:

```text
main asyncio/gRPC thread
ROS2 executor thread
shared command buffer protected by runtime synchronization
```

`SimulationEngine` is the only owner of the fixed-rate loop. ROS2 callbacks update `CommandBuffer` state only. MuJoCo stepping is requested by the engine through the runtime. `StartTrial` and `StopTrial` mark trial attribution; they do not start or stop the physics loop.

Task-specific behavior should live in `TaskAdapter` implementations with `before_step` and `after_step` hooks for reset rules, metrics, success/failure checks, and event emission.

Task adapters own success/failure evaluation. They update `task_state` and `task_payload` in the latest snapshot and emit task events into the engine queue. Unity decides whether a success/failure event should end the trial; the simulator does not automatically stop physics, teleoperation, or telemetry.

## Data Flow

```text
Unity Prepare Trial:
  LoadTask(robot_type, task_type)
  ResetTrial(trial_context, seed)

Unity Start Trial:
  StartTrial(trial_id)
  StreamSimulationState(trial_id, target_rate_hz)

Unity Finish Trial:
  StopTrial(trial_id, reason)
```

## Development Setup

This project uses the conda environment `ik_env` and ROS2 Humble. Before running, checking, or compiling the project in a new shell, activate both environments:

```bash
conda activate ik_env
source /opt/ros/humble/setup.bash
```

Run these commands in a bash shell. If the interactive shell is zsh, use `bash` first or run the command through `bash -lc`.

If `conda activate` is not available in a non-interactive shell, initialize conda first with your local conda installation path, then activate `ik_env`.

Install the Python package in editable mode:

```bash
python -m pip install -e ".[dev]"
```

If the package is not installed yet, use `PYTHONPATH=src:$PYTHONPATH` when running commands from the repository root. Keep `$PYTHONPATH` in the value so ROS2 paths added by `source /opt/ros/humble/setup.bash` are not overwritten.

Generate Python gRPC code from the protobuf definition:

```bash
./scripts/generate_proto.sh
```

Generated files under `src/simulator_server/generated/` are committed to this repository so the service can be inspected and run without regenerating proto code first. Regenerate them whenever `protos/research_simulation.proto` changes.

`dm_control` may require a working MuJoCo/OpenGL setup. For headless Linux operation, configure EGL or OSMesa according to the deployment machine.

The runtime uses `dm_control.mujoco.Physics` and `dm_control.rl.control.Environment` directly. If the installed `dm_control` and `mujoco` packages are incompatible, startup or task loading should fail clearly instead of falling back to a second stepping path.

ROS2 writes logs under `~/.ros/log` by default. In restricted shells or sandboxed checks, set `ROS_LOG_DIR=/tmp` before starting the server.

## Compile and Check

Use the same environment setup before checks:

```bash
conda activate ik_env
source /opt/ros/humble/setup.bash
python -m py_compile src/simulator_server/*.py src/simulator_server/runtime/*.py
python -m pytest
```

## Run

```bash
conda activate ik_env
source /opt/ros/humble/setup.bash
python -m simulator_server.main --config configs/simulator_server.yaml
```

After editable install, the console script is also available:

```bash
simulator-server --config configs/simulator_server.yaml
```

Without editable install, run from the repository root with:

```bash
PYTHONPATH=src:$PYTHONPATH python -m simulator_server.main --config configs/simulator_server.yaml
```

Launch the server with a dm_control debug viewer:

```bash
PYTHONPATH=src:$PYTHONPATH python -m simulator_server.main \
  --config configs/simulator_server.yaml \
  --viewer \
  --viewer-task empty
```

`--viewer` starts the gRPC/ROS server and opens a dm_control viewer. The viewer
drives the same dm_control `Environment` owned by `SimulationEngine`; the
headless fixed-rate driver is disabled in this mode so there is still only one
physics loop owner.

To inspect a specific task scene in the viewer, load it at viewer startup:

```bash
PYTHONPATH=src:$PYTHONPATH python -m simulator_server.main \
  --config configs/simulator_server.yaml \
  --viewer \
  --viewer-task pick_place
```

In `--viewer` mode, gRPC `LoadTask` requests reload the viewer renderer on the
next viewer frame, so the debug window can follow task scene changes requested
by Unity or the fake client.

To launch only the viewer without the gRPC/ROS server:

```bash
PYTHONPATH=src:$PYTHONPATH python -m simulator_server.main \
  --config configs/simulator_server.yaml \
  --viewer-only \
  --viewer-task empty
```

## Smoke Test

Start the server in one terminal first, then run the fake client from another
terminal:

```bash
conda activate ik_env
source /opt/ros/humble/setup.bash
PYTHONPATH=src:$PYTHONPATH python clients/fake_simulation_client.py --address localhost:50062
```

To verify loading a task a second time in the same client process:

```bash
PYTHONPATH=src:$PYTHONPATH python clients/fake_simulation_client.py \
  --address localhost:50062 \
  --second-load
```

If the client reports that `SimulatorServer is not reachable`, the server is not
listening on `localhost:50062` or exited during startup. Check the server
terminal first.

## Current Status

This is an early implementation with the gRPC service surface, generated protocol code, `SimulationEngine` fixed-loop ownership, `CommandBuffer`, dm_control `TaskAdapter` subclasses, robot config validation, robot assets selected by `robot_type`, a `dm_control` runtime path, simulator-owned robot assets with position actuators, ROS2 bridge basics, viewer scene reload on `LoadTask`, and first-pass `pick_place`, `push_t`, and `insert_block` task scenes/adapters. Unity-side task-metric handling, optional research observation topics, contact extraction, and task geometry tuning are the next implementation layer.

See [Experiment Architecture and Call Flow](docs/EXPERIMENT_FLOW.md) for the target three-service orchestration model.
