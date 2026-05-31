from __future__ import annotations

import asyncio
import logging

import grpc

from simulator_server.config import load_config, parse_args
from simulator_server.generated import research_simulation_pb2_grpc
from simulator_server.runtime.dm_control_runtime import DmControlRuntime
from simulator_server.services import ResearchSimulationServicer


async def serve() -> None:
    args = parse_args()
    config = load_config(args.config)
    runtime = DmControlRuntime(config)

    server = grpc.aio.server()
    research_simulation_pb2_grpc.add_ResearchSimulationServiceServicer_to_server(
        ResearchSimulationServicer(config, runtime),
        server,
    )
    address = f"{config.server.host}:{config.server.simulation_port}"
    server.add_insecure_port(address)
    await server.start()
    logging.info("ResearchSimulationService listening on %s", address)
    await server.wait_for_termination()


def main() -> None:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    asyncio.run(serve())


if __name__ == "__main__":
    main()
