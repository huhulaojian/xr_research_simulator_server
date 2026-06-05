from __future__ import annotations

import asyncio
import logging
import threading
from dataclasses import dataclass

import grpc

from simulator_server.config import load_config, parse_args
from simulator_server.control.command_buffer import CommandBuffer
from simulator_server.core.engine import SimulationEngine
from simulator_server.generated import research_simulation_pb2_grpc
from simulator_server.robots.teleop_config import load_teleop_robot_config
from simulator_server.robots.validation import validate_robot_asset
from simulator_server.ros.bridge import RosBridge
from simulator_server.runtime.dm_control_runtime import DmControlRuntime
from simulator_server.services import ResearchSimulationServicer
from simulator_server.tasks.registry import create_task_adapter


@dataclass
class AppComponents:
    config: object
    command_buffer: CommandBuffer
    runtime: DmControlRuntime
    engine: SimulationEngine


def _load_and_validate_config(args):
    config = load_config(args.config)
    teleop_robot_config = load_teleop_robot_config(config.teleop_server)
    validate_robot_asset(
        config.robot_asset.source,
        teleop_robot_config.control_joint_names,
        require_actuators=config.control.require_actuators,
    )
    return config, teleop_robot_config


def _build_components(args) -> AppComponents:
    config, _ = _load_and_validate_config(args)
    teleop_robot_config = load_teleop_robot_config(config.teleop_server)
    command_buffer = CommandBuffer(
        teleop_robot_config.control_joint_names,
        max_target_jump=config.control.max_target_jump,
        command_timeout_sec=config.control.command_timeout_sec,
        require_names=config.ros.joint_data_requires_names,
    )
    runtime = DmControlRuntime(config)
    engine = SimulationEngine(config, runtime, command_buffer)
    return AppComponents(config, command_buffer, runtime, engine)


def _load_viewer_task(args, engine: SimulationEngine) -> None:
    task_config = (engine.config.tasks.get("registry") or {}).get(args.viewer_task)
    if task_config is None:
        raise ValueError(f"Unknown viewer task: {args.viewer_task}")
    task = create_task_adapter(args.viewer_task, task_config)
    scene = engine.runtime.load_task(args.viewer_robot_type, args.viewer_task, task)
    engine.active_task = task
    engine.current_scene = scene
    engine.latest_frame = None


class ViewerEnvironment:
    def __init__(self, engine: SimulationEngine):
        self.engine = engine

    def reset(self):
        return self.engine.reset_environment_sync()

    def step(self, action):
        return self.engine.step_action_sync(action)

    def action_spec(self):
        return self.engine.action_spec_sync()

    def __getattr__(self, name):
        environment = self.engine.runtime.environment
        if environment is None:
            raise AttributeError(name)
        return getattr(environment, name)


class CommandBufferPolicy:
    def __init__(self, engine: SimulationEngine):
        self.engine = engine

    def __call__(self, _time_step):
        return self.engine.action_from_latest_command_sync()


def run_viewer(args, engine: SimulationEngine, load_task: bool = True) -> None:
    from dm_control import viewer

    if load_task:
        _load_viewer_task(args, engine)
    viewer.launch(
        ViewerEnvironment(engine),
        policy=CommandBufferPolicy(engine),
        title=f"XR Research Simulator - {args.viewer_task}",
    )


async def serve(components: AppComponents, start_headless_driver: bool = True) -> None:
    config = components.config
    engine = components.engine
    if start_headless_driver:
        await engine.start()
    ros_bridge = (
        RosBridge(config.ros, components.command_buffer, engine) if config.ros.enabled else None
    )
    if ros_bridge is not None:
        ros_bridge.start()

    server = grpc.aio.server()
    research_simulation_pb2_grpc.add_ResearchSimulationServiceServicer_to_server(
        ResearchSimulationServicer(config, engine),
        server,
    )
    address = f"{config.server.host}:{config.server.simulation_port}"
    server.add_insecure_port(address)
    try:
        await server.start()
        logging.info("ResearchSimulationService listening on %s", address)
        await server.wait_for_termination()
    finally:
        if ros_bridge is not None:
            ros_bridge.stop()
        if start_headless_driver:
            await engine.stop()


def main() -> None:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    args = parse_args()
    components = _build_components(args)
    if args.viewer_only:
        run_viewer(args, components.engine)
        return
    if args.viewer:
        _load_viewer_task(args, components.engine)
        server_thread = threading.Thread(
            target=lambda: asyncio.run(serve(components, start_headless_driver=False)),
            name="simulator-server",
            daemon=True,
        )
        server_thread.start()
        run_viewer(args, components.engine, load_task=False)
        return
    asyncio.run(serve(components, start_headless_driver=True))


if __name__ == "__main__":
    main()
