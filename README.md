# XR Research Simulator Server

Independent server-side simulator for XR teleoperation research, built around `dm_control` and MuJoCo.

This project implements Unity's `ResearchSimulationService` protocol. It is intentionally separate from the existing teleoperation server and the telemetry server. Its job is to own server-side task simulation and stream simulation state to Unity. Optional research logging data can be exposed as ROS2 topics for passive subscription by the telemetry server.

## Responsibilities

- Load task scenes requested by Unity through `LoadTask`.
- Reset trial-specific simulation state through `ResetTrial`.
- Start and stop trial simulation through `StartTrial` and `StopTrial`.
- Stream robot joint state, object poses, contacts, and task metrics through `StreamSimulationState`.
- Stream task-level events through `StreamTaskEvents`.
- Host task adapters implemented on top of `dm_control`.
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
xr_research_simulator_server  -> optional ROS2 publish sim state/event topics
xr_research_telemetry_server  <- ROS2 subscribe only
```

## ROS2 Integration Principle

Unity remains the orchestration client. It calls this simulator through gRPC to load, reset, start, stop, and stream simulation state. This simulator should not call the teleop server or telemetry server directly.

The existing teleop server already uses ROS2 to control the real robot or simulation backend. This simulator can follow the same local-PC ROS2 convention for optional research observation:

- Publish `/research/sim/state` when simulator state should be recorded outside the gRPC stream.
- Publish `/research/sim/event` for task success, failure, contact milestones, reset metadata, or other discrete task events.

These topics are optional and best treated as fire-and-forget data taps. The simulator must continue running even when no ROS2 subscriber is present. The telemetry server is the passive subscriber and owns attribution to the active trial.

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

If `conda activate` is not available in a non-interactive shell, initialize conda first with your local conda installation path, then activate `ik_env`.

Install the Python package in editable mode:

```bash
pip install -e ".[dev]"
```

Generate Python gRPC code from the protobuf definition:

```bash
./scripts/generate_proto.sh
```

`dm_control` may require a working MuJoCo/OpenGL setup. For headless Linux operation, configure EGL or OSMesa according to the deployment machine.

## Compile and Check

Use the same environment setup before checks:

```bash
conda activate ik_env
source /opt/ros/humble/setup.bash
python -m py_compile src/simulator_server/*.py src/simulator_server/runtime/*.py
pytest
```

## Run

```bash
conda activate ik_env
source /opt/ros/humble/setup.bash
python -m simulator_server.main --config configs/simulator_server.yaml
```

## Smoke Test

```bash
conda activate ik_env
source /opt/ros/humble/setup.bash
python clients/fake_simulation_client.py --address localhost:50062
```

## Current Status

This is an initial architecture skeleton. It includes the gRPC service surface, task/runtime abstraction, a `dm_control` runtime placeholder, configuration, protocol generation scripts, and project documentation. Real task MJCF assets and task adapters are the next implementation layer.

See [Experiment Architecture and Call Flow](docs/EXPERIMENT_FLOW.md) for the target three-service orchestration model.
