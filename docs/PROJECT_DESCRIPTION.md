# Project Description

## Name

XR Research Simulator Server

## Purpose

The XR Research Simulator Server is an independent server-side simulation service for XR teleoperation research. It uses `dm_control` as the simulation backend. Teleoperation commands arrive through local ROS2 topics from TeleopServer, and optional simulator data can be exposed as ROS2 topics for passive recording by the telemetry server. Unity integration is exposed through the `ResearchSimulationService` gRPC protocol.

The goal is to keep simulation, telemetry, and teleoperation as three separate projects with clear responsibilities.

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
- `StartTrial`: starts simulation for a trial ID.
- `StopTrial`: stops simulation for a trial ID.
- `StreamSimulationState`: streams robot joints, object poses, contacts, and task metrics.
- `StreamTaskEvents`: streams task-level discrete events.

## Runtime Design

The implementation is split into:

- gRPC service layer: protocol translation and Unity request handling only.
- runtime interface: backend-independent simulation API.
- `DmControlRuntime`: `dm_control` implementation.
- ROS2 bridge: `/switch_teleoperation`, `/joint_data`, and `/joint_states` integration.
- joint position controller: target buffering, target jump limiting, and actuator control.
- task registry: maps task types such as `pick_place`, `push_t`, and `insert_block` to MJCF assets.

The first implementation supports placeholder scene configs when MJCF files are not present, so protocol integration can be tested before final assets are ready.

Simulator-specific logic should not live in the gRPC service layer. The expected module boundaries are:

```text
services.py
  Unity gRPC binding and protobuf conversion only

runtime/
  simulation lifecycle, stepping, state extraction

ros/
  ROS2 node, topic subscribers/publishers, service handlers

control/
  joint position command buffer and actuator control policy

tasks/
  task registry and task-specific scene/object/metric logic
```

ROS2 callbacks should not step MuJoCo physics directly. They should update a command buffer. The simulation runtime consumes the latest accepted target during physics stepping.

## ROS2 Control and Observation Model

ROS2 is used as an internal local-PC integration layer, not as the Unity-facing client API. Unity still controls high-level lifecycle through gRPC.

After scene load, this simulator exposes a ROS2 service for teleoperation state:

- `/switch_teleoperation` as `std_srvs/srv/SetBool`
- `{data: true}` starts teleoperation.
- `{data: false}` stops teleoperation.

TeleopServer acts as the ROS2 service client and calls `/switch_teleoperation` before starting or stopping the `/joint_data` control stream.

After a simulator scene has been loaded, this simulator subscribes to:

- `/joint_data`

The `/joint_data` topic is published by TeleopServer as joint-space position control commands. SimulatorServer accepts those commands only when teleoperation is enabled through `/switch_teleoperation`. It should write actuator controls and let the simulated robot follow according to its physical state, rather than directly overwriting joint state.

When `/switch_teleoperation` receives `{data: false}`, the simulator keeps the last target pose and continues physical simulation without accepting new `/joint_data` commands.

The initial controller mode is position control. `/joint_data.position` becomes the target joint vector. The controller writes MuJoCo actuator controls and requires robot MJCF actuators. Direct qpos overwrites are not part of the normal control path.

The controller should enforce `control.max_target_jump` to reject or clamp sudden target jumps. This protects the simulation from a bad command frame or a joint ordering mismatch.

After scene load, this simulator publishes:

- `/joint_states`

The `/joint_states` topic provides the current simulated robot joint state for TeleopServer, ResearchTelemetryServer, or other local ROS2 consumers. Its publish rate is configured by `ros.joint_state_rate_hz` and defaults to 50 Hz.

ROS2 is required for normal simulator operation. If ROS2 is unavailable, the simulator should fail during startup instead of silently falling back to gRPC-only mode.

This simulator may publish:

- `/research/sim/state`
- `/research/sim/event`

The telemetry server may subscribe to those topics and write them into the currently active trial. This simulator should not publish commands to the teleop server, subscribe to telemetry topics, or require any acknowledgement from telemetry.

If simulator ROS2 messages do not carry `trial_id`, the telemetry server is responsible for assigning samples to the active trial time window opened by Unity's `RegisterTrialContext` call.

Teleoperation can be enabled before Unity calls `StartTrial`. In that case, SimulatorServer accepts `/joint_data` and drives the scene, but only frames produced after `StartTrial` are marked as active trial data.

## Robot Asset and Joint Alignment

Robot assets and control joint names must stay aligned with `xr_teleop_server_lite`.

The simulator keeps its own copy of robot assets inside this repository because TeleopServer robot assets do not define the actuator configuration needed by the simulator. TeleopServer does not care about MuJoCo actuators, so actuator edits should be made on the simulator-owned copy, not on TeleopServer's asset.

The default simulator robot asset is:

- `assets/robots/CASBOT02_7dof_with_Brainco/CASBOT02_ENCOS_7dof_shell_20251015.xml`

The upstream reference is:

- TeleopServer root: `/home/robbie/projects/xr_teleop_server_lite`
- Robot config: `configs/c02_7dof_with_hands_controller.yaml`
- MuJoCo model: `assets/mujoco/CASBOT02_7dof_with_Brainco/CASBOT02_ENCOS_7dof_shell_20251015.xml`

SimulatorServer should use TeleopServer's `control_joint_names` ordering for `/joint_data`, `/joint_states`, and `SceneConfig.robot_config.joint_names`. A mismatch between simulator robot joints, simulator actuators, and TeleopServer config should be treated as a startup/configuration error, not silently remapped.

## Expected Task Structure

```text
assets/
  robots/
    CASBOT02_7dof_with_Brainco/
      CASBOT02_ENCOS_7dof_shell_20251015.xml
      meshes/
  tasks/
    empty/
      # robot-only task; may directly load the robot asset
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

The `empty` task is a first-class task type for pure robot simulation. It loads only the robot asset and exposes the same ROS2 control/observation behavior without task objects. This is the preferred first integration target for validating TeleopServer `/joint_data` to SimulatorServer actuator control.

## Data Ownership

This simulator may record local debug traces later, but the canonical experiment registry belongs to `xr_research_telemetry_server`.

If simulator events need to be preserved in the shared research record, this server should publish ROS2 observation topics and let the telemetry server subscribe passively.

## Near-Term Milestones

1. Generate Python gRPC code from `protos/research_simulation.proto`.
2. Run the fake simulation client against the server.
3. Copy the TeleopServer robot asset into this repository.
4. Add simulator-owned position actuators to the copied robot MJCF.
5. Implement the `empty` robot-only task.
6. Add ROS2 bridge for `/switch_teleoperation`, `/joint_data`, and `/joint_states`.
7. Drive MuJoCo actuators from `/joint_data.position` with target jump limiting.
8. Add a real MJCF scene for one object task, preferably `pick_place`.
9. Populate `SceneConfig.objects` from MuJoCo body names.
10. Stream object poses and robot qpos/qvel from `dm_control`.
11. Add task metrics and task events.

## Future Extensions

- Optional ROS2 publishers for `/research/sim/state` and `/research/sim/event`.
- HDF5 debug traces for simulator-only inspection.
- Per-task reset distributions.
- Contact filtering and semantic contact IDs.
- Headless rendering or segmentation streams if needed later.
