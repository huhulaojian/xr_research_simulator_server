from __future__ import annotations

import argparse
import asyncio
import sys
import time

import grpc

from simulator_server.generated import research_simulation_pb2 as pb
from simulator_server.generated import research_simulation_pb2_grpc


def require_ack(label: str, response) -> None:
    print(f"{label}:", response.ack)
    if not response.ack.ok:
        print(f"{label} failed: {response.ack.message}", file=sys.stderr)
        raise SystemExit(1)


def print_scene(label: str, scene) -> None:
    object_ids = [obj.object_id for obj in scene.objects]
    print(
        f"{label} Scene:",
        f"scene_id={scene.scene_id}",
        f"task_type={scene.task_type}",
        f"objects={object_ids}",
    )


async def read_frames(stream, count: int, timeout_seconds: float) -> None:
    for _ in range(count):
        try:
            frame = await asyncio.wait_for(stream.read(), timeout=timeout_seconds)
        except asyncio.TimeoutError:
            print(
                "Timed out waiting for a simulation frame. "
                "If dm_control viewer is paused, click the viewer and press Space.",
                file=sys.stderr,
            )
            raise SystemExit(1)
        if frame == grpc.aio.EOF:
            print("Simulation state stream ended before returning enough frames.", file=sys.stderr)
            raise SystemExit(1)
        print("Frame:", frame.sequence, frame.sim_time)


async def run_trial(
    client,
    *,
    label: str,
    robot_type: str,
    task_type: str,
    frame_count: int,
    stream_timeout_seconds: float,
) -> None:
    trial_id = f"fake_sim_trial_{label}_{int(time.time())}"

    response = await client.LoadTask(
        pb.LoadTaskRequest(
            client_id="fake_sim_client",
            robot_type=robot_type,
            task_type=task_type,
        )
    )
    require_ack(f"{label} LoadTask", response)
    print_scene(f"{label} LoadTask", response.scene_config)

    response = await client.ResetTrial(
        pb.ResetTrialRequest(
            client_id="fake_sim_client",
            trial_context=pb.TrialContext(
                subject_id="fake_subject",
                session_id="fake_session",
                trial_id=trial_id,
                task_type=task_type,
                robot_type=robot_type,
                client_id="fake_sim_client",
            ),
            random_seed=1,
        )
    )
    require_ack(f"{label} ResetTrial", response)
    print_scene(f"{label} ResetTrial", response.scene_config)

    response = await client.StartTrial(
        pb.StartTrialRequest(client_id="fake_sim_client", trial_id=trial_id)
    )
    require_ack(f"{label} StartTrial", response)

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
    await read_frames(stream, frame_count, stream_timeout_seconds)

    response = await client.StopTrial(
        pb.StopTrialRequest(
            client_id="fake_sim_client",
            trial_id=trial_id,
            reason=f"{label} fake client done",
        )
    )
    require_ack(f"{label} StopTrial", response)


async def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--address", default="localhost:50062")
    parser.add_argument("--robot-type", default="CASBOT_02_7DA")
    parser.add_argument("--task-type", default="empty")
    parser.add_argument("--second-load", action="store_true")
    parser.add_argument("--second-robot-type", default="")
    parser.add_argument("--second-task-type", default="")
    parser.add_argument("--frames", type=int, default=3)
    parser.add_argument("--wait-seconds", type=float, default=3.0)
    parser.add_argument("--stream-timeout-seconds", type=float, default=5.0)
    args = parser.parse_args()

    async with grpc.aio.insecure_channel(args.address) as channel:
        try:
            await asyncio.wait_for(channel.channel_ready(), timeout=args.wait_seconds)
        except asyncio.TimeoutError:
            print(
                f"SimulatorServer is not reachable at {args.address}. "
                "Start the server in another terminal before running this client.",
                file=sys.stderr,
            )
            raise SystemExit(1)

        client = research_simulation_pb2_grpc.ResearchSimulationServiceStub(channel)

        try:
            await run_trial(
                client,
                label="First",
                robot_type=args.robot_type,
                task_type=args.task_type,
                frame_count=args.frames,
                stream_timeout_seconds=args.stream_timeout_seconds,
            )
        except grpc.aio.AioRpcError as exc:
            if exc.code() == grpc.StatusCode.UNAVAILABLE:
                print(
                    f"SimulatorServer is not reachable at {args.address}. "
                    "Start the server in another terminal before running this client.",
                    file=sys.stderr,
                )
                raise SystemExit(1) from exc
            raise

        if args.second_load:
            second_robot_type = args.second_robot_type or args.robot_type
            second_task_type = args.second_task_type or args.task_type
            await run_trial(
                client,
                label="Second",
                robot_type=second_robot_type,
                task_type=second_task_type,
                frame_count=args.frames,
                stream_timeout_seconds=args.stream_timeout_seconds,
            )


if __name__ == "__main__":
    asyncio.run(main())
