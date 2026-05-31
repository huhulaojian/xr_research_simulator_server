from __future__ import annotations

import argparse
import asyncio
import time

import grpc

from simulator_server.generated import research_simulation_pb2 as pb
from simulator_server.generated import research_simulation_pb2_grpc


async def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--address", default="localhost:50062")
    args = parser.parse_args()

    trial_id = f"fake_sim_trial_{int(time.time())}"
    async with grpc.aio.insecure_channel(args.address) as channel:
        client = research_simulation_pb2_grpc.ResearchSimulationServiceStub(channel)

        response = await client.LoadTask(
            pb.LoadTaskRequest(
                client_id="fake_sim_client",
                robot_type="simulator",
                task_type="pick_place",
            )
        )
        print("LoadTask:", response.ack)

        response = await client.ResetTrial(
            pb.ResetTrialRequest(
                client_id="fake_sim_client",
                trial_context=pb.TrialContext(
                    subject_id="fake_subject",
                    session_id="fake_session",
                    trial_id=trial_id,
                    task_type="pick_place",
                    robot_type="simulator",
                    client_id="fake_sim_client",
                ),
                random_seed=1,
            )
        )
        print("ResetTrial:", response.ack)

        response = await client.StartTrial(
            pb.StartTrialRequest(client_id="fake_sim_client", trial_id=trial_id)
        )
        print("StartTrial:", response.ack)

        stream = client.StreamSimulationState(
            pb.StateStreamRequest(
                client_id="fake_sim_client",
                trial_id=trial_id,
                target_rate_hz=10,
                include_robot=True,
                include_objects=True,
                include_contacts=True,
            )
        )
        for _ in range(3):
            frame = await stream.read()
            print("Frame:", frame.sequence, frame.sim_time)

        response = await client.StopTrial(
            pb.StopTrialRequest(
                client_id="fake_sim_client",
                trial_id=trial_id,
                reason="fake client done",
            )
        )
        print("StopTrial:", response.ack)


if __name__ == "__main__":
    asyncio.run(main())
