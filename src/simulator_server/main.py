from __future__ import annotations

import asyncio
import logging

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


async def serve() -> None:
    args = parse_args()
    config = load_config(args.config)
    teleop_robot_config = load_teleop_robot_config(config.teleop_server)
    validate_robot_asset(
        config.robot_asset.source,
        teleop_robot_config.control_joint_names,
        require_actuators=config.control.require_actuators,
    )
    command_buffer = CommandBuffer(
        teleop_robot_config.control_joint_names,
        max_target_jump=config.control.max_target_jump,
        command_timeout_sec=config.control.command_timeout_sec,
        require_names=config.ros.joint_data_requires_names,
    )
    runtime = DmControlRuntime(config)
    engine = SimulationEngine(config, runtime, command_buffer)
    await engine.start()
    ros_bridge = RosBridge(config.ros, command_buffer, engine) if config.ros.enabled else None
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
        await engine.stop()


def main() -> None:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    asyncio.run(serve())


if __name__ == "__main__":
    main()
