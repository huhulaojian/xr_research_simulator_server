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
- Subscribe to TeleopServer `/control_mux/input/teleop/joint_cmd` position commands and apply them through actuator control.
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
xr_teleop_server_lite         -> ROS2 call /motion/upper_body_debug on simulator
xr_research_simulator_server  <- ROS2 subscribe /control_mux/input/teleop/joint_cmd
xr_research_simulator_server  -> ROS2 publish /joint_states
xr_research_simulator_server  -> optional ROS2 publish sim state/event topics
xr_research_telemetry_server  <- ROS2 subscribe only
```

## ROS2 Integration Principle

Unity remains the orchestration client. It calls this simulator through gRPC to load, reset, start, stop, and stream simulation state. gRPC handlers are bindings for Unity, not the home for simulator behavior. Runtime, ROS2 control, task stepping, and physics logic should live below the gRPC service layer.

The existing teleop server already uses ROS2 to control the real robot or simulation backend. This simulator follows the same local-PC ROS2 convention:

- Expose `/motion/upper_body_debug` as `std_srvs/srv/SetBool`.
- Accept named `/control_mux/input/teleop/joint_cmd` joint-space position commands only when teleoperation is enabled.
- Write actuator controls so the simulated robot follows according to physical state.
- Hold the last target and continue physical simulation when teleoperation is disabled.
- Hold the last accepted target on command timeout.
- Enforce `control.max_target_jump` to protect against sudden command discontinuities.
- Publish `/joint_states` for TeleopServer control joints plus configured additional feedback joints after scene load. The default publish rate is 50 Hz and is configured by `ros.joint_state_rate_hz`.
- Start the ROS2 node when SimulatorServer starts so `/motion/upper_body_debug` can be discovered before scene load.
- Require ROS2 for normal startup. If ROS2 is unavailable, startup should fail.

The ROS bridge also publishes `/research/sim/state` as `std_msgs/String` containing versioned `simulation_state_v1` JSON. Configure `ros.simulation_state_topic` and `ros.simulation_state_rate_hz` (default 60 Hz). Each unique active-trial frame contains its trial ID, sequence, simulator time/UTC, MuJoCo world-frame object poses, contacts and task metrics. Robot feedback remains on JointState. Publication reads the latest immutable frame without consuming task events, stepping physics or waiting for telemetry. Telemetry subscribes passively, validates trial attribution and writes JSONL; it needs no simulation gRPC/proto dependency. A separate `/research/sim/event` publisher is not added; telemetry derives task-state changes from the state stream.

## Current TeleopServer Integration

Supported fixed-base assemblies are `CASBOT_02_7DA + brainco_hand + arms`
(38 control joints plus waist feedback) and `CASBOT_W1 + f90_gripper + arms`
(20 control joints). The bridge exposes the ROS command interfaces at startup:

| Teleop transport / profile | Command topic and type | SetBool service |
| --- | --- | --- |
| `fake_joints` / `joint_base_fake_joints` (current C02 cartesian/joint selection) | `/joint_data`, `sensor_msgs/msg/JointState` | `/switch_teleoperation` |
| `joint_base` / `upper_body_joint_position` | `/control_mux/input/teleop/joint_cmd`, `crb_ros_msg/msg/UpperJointData` | `/motion/upper_body_debug` |

Both services update the same teleoperation state; both command topics use the
same command buffer, measured-position hold, jump limit, and timeout policy.
Use one teleop transport at a time. `/joint_states` always carries measured
feedback; the robot configuration also publishes `/joint_state` for fake-joints
profiles, including the configured additional waist feedback on C02.

Set `teleop.is_debug: false` in TeleopServer to enable ROS output, then select
this exact assembly/scope from `ListRobots`; remembered selections can otherwise
choose a different assembly. The current `RL` configuration can be used as-is;
no TeleopServer profile change is needed.

The fake-joints message can contain only control joints or append base
pseudo-joints. `ros.fake_base_joint_names` lists the channels validated and
ignored for the fixed base (defaults: `linear_x`, `linear_y`, `angular`, `linear`,
`linear_scale`, `angular_scale`). Unknown names, duplicate names, non-finite
values and mismatched lengths remain invalid. C02 and W1 enable
`allow_partial_commands` and accept named subsets for acquisition, reset/stop,
and headless control through both ROS command interfaces;
omitted joints keep their last target, initially seeded from measured positions.
Empty frames and frames containing only ignored base channels remain invalid.
C02 waist yaw remains feedback-only and is rejected as a command target.
`ros.fake_joint_data_topic` and `ros.fake_teleoperation_switch_service` configure
the additional endpoints. TeleopServer's relative `joint_data` resolves to
`/joint_data` in its default root namespace; adjust the simulator topic when
using a namespace.

Both interfaces apply named `position` targets through existing position
actuators. `UpperJointData.time_ref` and `vel_scale` do not implement a motion
trajectory controller in this simulator. The fixed-base implementation does
not consume the base Twist command or move the base from pseudo-joints.

The C02 arm position actuators use `kp=300` and per-joint `damping=30` to
reduce following lag; other joints retain their existing settings. Restart or
reload the robot scene after changing the MJCF. Viewer mode uses dm_control's
own physics clock (default speed 1x), not the headless physics-rate sleep loop.
The displayed speed multiplier should remain at 1x when assessing following.

It receives the teleop input topic directly; it does not simulate control_mux
arbitration.

`/motion/status` (`std_msgs/msg/String`) is published at 10 Hz and immediately
after successful mode changes through either service. Its `mode:` field is `UPPER_BODY_DEBUG` while
teleoperation is enabled and `IDLE` otherwise. Mode entry fails before a real
robot scene is loaded. StopTeleop confirms mode exit through this status topic.

Load/reset the scene before StartTeleop. Physics and `/joint_states` must keep
running before StartControl. Stream valid V3 SyncRobot requests, then invoke
StartControl with the returned teleop session ID and client ID. StartControl
success starts acquisition; tracking begins only after the teleop hold and
feedback checks pass. In the current ROS transports, StopControl alone does not
disable mode; the existing load/reset guard therefore requires mode exit,
currently provided through StopTeleop. Resetting while mode is enabled is rejected. Scene and viewer
resets discard previous commands and hold the current reset pose. Re-entering
mode seeds the jump filter from measured joints; disabling mode holds the last
target.

`ResearchSimulationService` is unchanged. The experimental session ID and V3
teleop session ID are separate client-side identifiers.

HTC now uses one Teleop session per trial: confirm StopTeleop
success and finalize the previous trial, let Simulator load/reset robot and task
objects while mode is disabled, then automatically create the next session and
synchronize fresh state. Wait for A before registering/starting the next trial and
control. Reset occurs every trial; Teleop ResetControl is not used. This preserves
the existing mode guard and confines implementation changes to HTC Research's
orchestration, session resources, UI and buttons. HTC implements this sequence; real-service acceptance remains pending. See [current experiment flow](docs/EXPERIMENT_FLOW.md)
and the [lifecycle design and validation](docs/RESEARCH_LIFECYCLE_RECOMMENDATIONS.md).

Source a native ROS workspace providing compiled `crb_ros_msg` type support,
not just its Python message definitions. The commands below use the local
`casbot_ws` workspace. Simulation loads its models and joint configurations
from this repository and does not require a TeleopServer checkout.
The joint snapshot is exported from TeleopServer `RobotRuntimeSpec.final_joint_names`;
compare it with `StartTeleopResponse.robot_config.joint_name` before control.

## Robot Asset Alignment

Robot assets and joint names should stay aligned with TeleopServer, but the simulator owns its local asset copy because it needs actuator definitions that TeleopServer does not use.

Simulator-owned default robot asset:

```text
assets/robots/CASBOT02_7dof_with_Brainco/CASBOT02_ENCOS_7dof_shell_20251015.xml
```

The C02 model's `brainco_finger` default owns the dynamics of all 22 finger
joints: damping `4`, armature `0.001`, position gain `80`, and actuator torque
limited to ±20 N·m. These are simulator tuning values, not measured motor
specifications. Finger damping and armature no longer inherit the whole-body
defaults (`60` and `0.1`). The ten fingertip marker bodies retain their imported
mass; MuJoCo infers their center of mass and inertia from the mesh instead of
using the erroneous imported 10 cm center offset and `0.163625` inertia.

At the existing 5 ms timestep, direct 0.5/1.0 rad steps reach and remain within
5% error in approximately 0.16/0.23 seconds in both directions with contacts
disabled (previously over 2 seconds). This measures actuator response, excluding
command transport and collision blocking. Directly connected links use MuJoCo's
parent/child collision filtering. Explicit exclusions also cover each palm
(`wrist_roll_link`) against its thumb proximal link: the intervening metacarpal
otherwise allows adjoining housings to collide and obstruct opening. The existing
wrist yaw/roll housing exclusions remain in place. Different fingers and external
objects still collide; a fully closed simultaneous fist may encounter legitimate
finger/finger contact.

Regression tests in `tests/test_c02_finger_dynamics.py` verify 0.5 rad opening and
closing within 250 ms with contacts enabled, unobstructed reopening after a fist,
adjacent-link filtering across finger ranges, and palm/thumb contact with external
boxes and planes. They also check finite states, force limits and solver warnings.
Reload the task to rebuild an already loaded model after changing these values.

Local robot configurations and upstream asset provenance:

```text
Simulator-owned robot configs (relative to this repository):
  configs/robot_c02_brainco_arms.yaml
  configs/robot_w1_f90_arms.yaml

Upstream repository (provenance only):
  xr_teleop_server_lite/assets/mujoco/
```

SimulatorServer uses the exported `control_joint_names` ordering for `/control_mux/input/teleop/joint_cmd`. `SceneConfig.robot_config.joint_names`, ROS `/joint_states`, and gRPC robot state share the same ordering: control joints followed by `additional_feedback_joint_names` from the same robot config. C02 exposes 39 feedback joints, including `waist_yaw_joint`, with matching scene joint limits; its command targets remain the 38 control joints. Additional feedback joints report measured position and velocity without becoming command targets. A control joint mismatch is a configuration error.

`configs/simulator_server.yaml` only lists `robots.default` and `robots.configs`.
Each referenced robot file owns its `asset` paths, actuator mode, base offset,
control/feedback joint lists, optional `initial_joint_positions`, and
`joint_state_topics`. Asset source paths and robot config paths resolve from
the simulator repository root (the parent of the server config's directory).
The joint field is always `control_joint_names`; startup validates it against
the local model and position actuators. Upstream source locations are comments
for provenance and are never opened at runtime. Configuration uses the
`robots` catalog; the former `teleop_server` and inline asset blocks have been
removed. `LoadTask(robot_type, task_type)` selects both the model and
its joint contract, clears old commands, and retains the shared ROS bridge.

The simulator-owned robot copy uses a fixed base for the first implementation. Position actuators should be added for `control_joint_names`; other movable joints should use weak hold behavior.

The `empty` task loads the robot asset selected by `robot_type` directly. Object
tasks compose their task bodies into the selected robot MJCF before loading.
Use `empty` first to validate ROS2 `/control_mux/input/teleop/joint_cmd` to MuJoCo actuator control
before adding object tasks such as `pick_place`.

### CASBOT W1 with F90

Load `CASBOT_W1` with `empty`, `pick_place`, `push_t`, or `insert_block`.
`configs/robot_w1_f90_arms.yaml` follows Teleop Lite's registry order: seven
left-arm joints, seven right-arm joints, head yaw/pitch, waist pitch, lift,
and left/right grippers. The snapshot includes the teleop initial arm pose,
lift/waist pose, and an open gripper pose satisfying the linkage constraints.

Both W1 feedback configurations from Teleop Lite's
`configs/robots/casbot_w1/ros.yaml` work without simulator changes:

| Teleop profile | Transport | Feedback topics |
| --- | --- | --- |
| `articulated_fake_joints` | `fake_joints` | `/joint_state` (all 20 joints) |
| `articulated_w1_joint_states` | `w1_joint_states` | `/robot/left/joint_states`, `/robot/right/joint_states` |

All three topics publish concurrently at `ros.joint_state_rate_hz` while W1
is loaded, using the same measured position, velocity, and timestamp. Each split
packet contains exactly its seven arm joints. Head, waist, lift, and gripper
feedback is available only on the aggregated topics. Split feedback uses canonical
`left_joint1`/`right_joint1` names, which the W1 transport accepts directly.
The `joint_state_topics` mapping in each robot file selects the topics and
their joint order (`all` means the complete feedback list).

Both profiles send JointState commands on `/joint_data` and use the SetBool
service `/switch_teleoperation`. In Teleop Lite, select either profile for its
`pipeline_profiles.cartesian` entry; the simulator supports both. Set
`teleop.is_debug: false`, select the W1/F90 assembly, and load the W1 scene
before starting teleoperation.

The simulator owns `assets/robots/W1_Integer/`, copied from Teleop Lite's
`assets/mujoco/W1_Integer/`. Its primary lift and gripper driver joints use
the teleop wire names and position actuator naming convention. The second
lift stage and gripper linkages retain their source equality constraints.
The chassis stays fixed; base pseudo-joints are validated and ignored.
Source model limits are preserved, including lift `[0, 0.48]` and waist pitch
`[0, 0.34]`; the actuator control ranges enforce these even though the teleop
mobile mapper permits larger ranges. Grippers use `0` closed / `1` open.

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

Headless timing uses `simulation.timestep` as the actual MuJoCo timestep,
with one physics step per engine cycle. `physics_rate_hz` must equal
`1 / timestep` (default: 200 Hz and 0.005 s), or be 0 to derive the period from
timestep. Invalid or inconsistent clock settings fail during config loading.
The engine schedules against monotonic deadlines and subtracts computation
and timer overhead from the next wait. After a long stall it rebases the
schedule instead of issuing an unbounded burst of catch-up steps. Real-time
speed still depends on each physics cycle fitting within the configured
period. Viewer mode uses the same configured physics timestep and keeps its
own dm_control clock; it does not start the headless driver.

The three task tables define a load-bearing contact profile in their scene XML:
`solref="0.01 1"`, `solimp="0.999 0.999 0.001"`, `priority="1"`, and zero margin.
The 10 ms response time is twice the default 5 ms physics step; the high,
constant impedance limits compression under sustained pressure. Table priority
prevents softer object/robot defaults from diluting this profile. It applies to
contacts with the table, including direct hand/table contact.

At 100 N downward load, measured maximum table penetration changed from
10.05 to 0.050 mm for pick/place, 2.52 to 0.013 mm for push-T, and 8.38 to
0.042 mm for insertion. Upward recovery speed after releasing that load is below
0.003 m/s. `tests/test_table_contact.py` checks both robot assemblies with 20,
100 and 200 N loads, a position-driven press and retraction, and 1/5 cm drops.
These are controlled load/placement tests; faster impacts still have timestep-
dependent transient penetration. Reload a task to apply edited scene parameters.

`SimulationEngine` is the only owner of the fixed-rate loop. ROS2 callbacks update `CommandBuffer` state only. MuJoCo stepping is requested by the engine through the runtime. `StartTrial` and `StopTrial` manage trial attribution and task lifecycle/clock; they do not start or stop the physics loop or change ROS mode.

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
source /home/robbie/projects/casbot_ws/install/setup.bash
```

Run these commands in a bash shell. If the interactive shell is zsh, use `bash` first or run the command through `bash -lc`.

If `conda activate` is not available in a non-interactive shell, initialize conda first with your local conda installation path, then activate `ik_env`.

Install the Python package in editable mode:

```bash
python -m pip install -e ".[dev]"
```

If the package is not installed yet, use `PYTHONPATH=src:$PYTHONPATH` when running commands from the repository root. Keep `$PYTHONPATH` in the value so ROS2 paths added by `source /opt/ros/humble/setup.bash
source /home/robbie/projects/casbot_ws/install/setup.bash` are not overwritten.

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
source /home/robbie/projects/casbot_ws/install/setup.bash
python -m py_compile src/simulator_server/*.py src/simulator_server/runtime/*.py
python -m pytest
```

## Run

```bash
conda activate ik_env
source /opt/ros/humble/setup.bash
source /home/robbie/projects/casbot_ws/install/setup.bash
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

For W1, add `--viewer-robot-type CASBOT_W1`. Without this option, the viewer
uses `robots.default` from the server configuration.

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
source /home/robbie/projects/casbot_ws/install/setup.bash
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

This is an early implementation with the gRPC service surface, generated protocol code, `SimulationEngine` fixed-loop ownership, `CommandBuffer`, dm_control `TaskAdapter` subclasses, robot config validation, robot assets selected by `robot_type`, a `dm_control` runtime path, simulator-owned robot assets with position actuators, ROS2 bridge basics, viewer scene reload on `LoadTask`, and first-pass `pick_place`, `push_t`, and `insert_block` task scenes/adapters. HTC already consumes task metrics and task events and displays the server countdown. Current HTC Research requires the simulator; local task-objective components are not an enabled fallback. HTC now closes each Teleop session before simulator load/reset. ROS simulation-state recording is implemented and has passed PC three-service validation. Contact extraction and task geometry tuning remain follow-up work; HTC validation of the newly added recording streams remains pending.

See [Current Research Experiment Flow](docs/EXPERIMENT_FLOW.md) for implemented orchestration and pending real-service validation.

## HTC 练习上下文（2026-11-21）

Research `TrialContext` 新增 `purpose`、`calibration_id`、`practice_stage`，经 ResetTrial 原样传入任务与运行时上下文。练习教学/队列由 HTC 持有；仿真沿用相同任务、时限、物理复位与终态，不增加眼动校准任务，也不在眼动参考采集阶段启动 Trial。该协议更新不涉及遥操服务端或 ARGUS。

## Offline research analysis

Simulator owns live physics, task evaluation and asset-source metadata; Telemetry captures and archives the raw evidence. Offline audits, clock mapping, five-point correction, AOI, statistics/information theory and Rerun are maintained only in [xr_research_analysis](../xr_research_analysis/docs/OFFLINE_ANALYSIS.md). Existing raw archives remain read-only. Physical task validation/benchmarks remain simulator development tools; they do not replace experimental-data analysis.
