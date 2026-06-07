from __future__ import annotations

import asyncio
import sys
import threading
from dataclasses import dataclass

import grpc
from loguru import logger

from simulator_server.config import load_config, parse_args
from simulator_server.control.command_buffer import CommandBuffer
from simulator_server.core.engine import SimulationEngine
from simulator_server.generated import research_simulation_pb2_grpc
from simulator_server.robots.teleop_config import load_teleop_robot_config
from simulator_server.robots.validation import validate_robot_asset
from simulator_server.ros.bridge import RosBridge
from simulator_server.runtime.dm_control_runtime import DmControlRuntime
from simulator_server.services import ResearchSimulationServicer
from simulator_server.viewer import load_viewer_task, run_viewer


@dataclass
class AppComponents:
    config: object
    command_buffer: CommandBuffer
    runtime: DmControlRuntime
    engine: SimulationEngine


def _load_and_validate_config(args):
    config = load_config(args.config)
    teleop_robot_config = load_teleop_robot_config(config.teleop_server)
    for robot_asset in config.robot_assets.values():
        validate_robot_asset(
            robot_asset.source,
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
        logger.info("ResearchSimulationService listening on {}", address)
        await server.wait_for_termination()
    finally:
        if ros_bridge is not None:
            ros_bridge.stop()
        if start_headless_driver:
            await engine.stop()


def configure_logging() -> None:
    logger.remove()
    logger.add(
        sys.stderr,
        level="INFO",
        format="{time:YYYY-MM-DD HH:mm:ss.SSS} {level:<8} {message}",
    )


def main() -> None:
    configure_logging()
    args = parse_args()
    components = _build_components(args)
    if args.viewer_only:
        run_viewer(
            components.engine,
            task_type=args.viewer_task,
            robot_type=args.viewer_robot_type,
        )
        return
    if args.viewer:
        load_viewer_task(components.engine, args.viewer_task, args.viewer_robot_type)
        server_thread = threading.Thread(
            target=lambda: asyncio.run(serve(components, start_headless_driver=False)),
            name="simulator-server",
            daemon=True,
        )
        server_thread.start()
        run_viewer(
            components.engine,
            task_type=args.viewer_task,
            robot_type=args.viewer_robot_type,
            load_task=False,
        )
        return
    asyncio.run(serve(components, start_headless_driver=True))


if __name__ == "__main__":
    main()
