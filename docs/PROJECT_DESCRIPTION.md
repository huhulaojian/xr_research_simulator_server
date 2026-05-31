# Project Description

## Name

XR Research Simulator Server

## Purpose

The XR Research Simulator Server is an independent server-side simulation service for XR teleoperation research. It implements Unity's `ResearchSimulationService` protocol and uses `dm_control` as the simulation backend. Teleoperation commands arrive through local ROS2 topics from TeleopServer, and optional simulator data can be exposed as ROS2 topics for passive recording by the telemetry server.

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

## Primary Goals

- Run research task simulation outside Unity.
- Use `dm_control`/MuJoCo as the physics backend.
- Subscribe to TeleopServer ROS2 joint data and use it to drive the simulated robot.
- Publish standard ROS2 joint state after scene load for other services to observe.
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

- gRPC service layer: protocol translation and request handling.
- runtime interface: backend-independent simulation API.
- `DmControlRuntime`: `dm_control` implementation.
- task registry: maps task types such as `pick_place`, `push_t`, and `insert_block` to MJCF assets.

The first implementation supports placeholder scene configs when MJCF files are not present, so protocol integration can be tested before final assets are ready.

## ROS2 Control and Observation Model

ROS2 is used as an internal local-PC integration layer, not as the Unity-facing client API. Unity still controls high-level lifecycle through gRPC.

After scene load, this simulator exposes a ROS2 service for teleoperation state:

- `/switch_teleoperation` as `std_srvs/srv/SetBool`
- `{data: true}` starts teleoperation.
- `{data: false}` stops teleoperation.

TeleopServer acts as the ROS2 service client and calls `/switch_teleoperation` before starting or stopping the `/joint_data` control stream.

After a simulator scene has been loaded, this simulator subscribes to:

- `/joint_data`

The `/joint_data` topic is published by TeleopServer and is used as the control input for moving the simulated robot.

After scene load, this simulator publishes:

- `/joint_states`

The `/joint_states` topic provides the current simulated robot joint state for TeleopServer, ResearchTelemetryServer, or other local ROS2 consumers.

This simulator may publish:

- `/research/sim/state`
- `/research/sim/event`

The telemetry server may subscribe to those topics and write them into the currently active trial. This simulator should not publish commands to the teleop server, subscribe to telemetry topics, or require any acknowledgement from telemetry.

If simulator ROS2 messages do not carry `trial_id`, the telemetry server is responsible for assigning samples to the active trial time window opened by Unity's `RegisterTrialContext` call.

## Expected Task Structure

```text
assets/
  tasks/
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

## Data Ownership

This simulator may record local debug traces later, but the canonical experiment registry belongs to `xr_research_telemetry_server`.

If simulator events need to be preserved in the shared research record, this server should publish ROS2 observation topics and let the telemetry server subscribe passively.

## Near-Term Milestones

1. Generate Python gRPC code from `protos/research_simulation.proto`.
2. Run the fake simulation client against the server.
3. Add a real MJCF scene for one task, preferably `pick_place`.
4. Populate `SceneConfig.objects` from MuJoCo body names.
5. Stream object poses and robot qpos/qvel from `dm_control`.
6. Add task metrics and task events.

## Future Extensions

- Optional ROS2 publishers for `/research/sim/state` and `/research/sim/event`.
- HDF5 debug traces for simulator-only inspection.
- Per-task reset distributions.
- Contact filtering and semantic contact IDs.
- Headless rendering or segmentation streams if needed later.
