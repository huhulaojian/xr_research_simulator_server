from __future__ import annotations

import asyncio

from simulator_server.config import AppConfig
from simulator_server.core.engine import SimulationEngine
from simulator_server.generated import research_simulation_pb2 as pb
from simulator_server.generated import research_simulation_pb2_grpc
from simulator_server.proto_convert import (
    ack,
    event_to_pb,
    frame_to_pb,
    message_to_dict,
    scene_config_to_pb,
)


class ResearchSimulationServicer(
    research_simulation_pb2_grpc.ResearchSimulationServiceServicer
):
    def __init__(self, config: AppConfig, engine: SimulationEngine):
        self.config = config
        self.engine = engine

    async def LoadTask(self, request, context):
        try:
            scene = await self.engine.load_task(request.robot_type, request.task_type)
            return pb.LoadTaskResponse(ack=ack(True, "loaded"), scene_config=scene_config_to_pb(scene))
        except Exception as exc:
            return pb.LoadTaskResponse(ack=ack(False, str(exc)))

    async def ResetTrial(self, request, context):
        try:
            scene = await self.engine.reset_trial(
                message_to_dict(request.trial_context),
                request.random_seed,
            )
            return pb.ResetTrialResponse(ack=ack(True, "reset"), scene_config=scene_config_to_pb(scene))
        except Exception as exc:
            return pb.ResetTrialResponse(ack=ack(False, str(exc)))

    async def StartTrial(self, request, context):
        try:
            sim_time = await self.engine.start_trial(request.trial_id)
            return pb.StartTrialResponse(ack=ack(True, "started"), sim_time=sim_time)
        except Exception as exc:
            return pb.StartTrialResponse(ack=ack(False, str(exc)), sim_time=0.0)

    async def StopTrial(self, request, context):
        try:
            sim_time = await self.engine.stop_trial(request.trial_id, request.reason)
            return pb.StopTrialResponse(ack=ack(True, "stopped"), sim_time=sim_time)
        except Exception as exc:
            return pb.StopTrialResponse(ack=ack(False, str(exc)), sim_time=0.0)

    async def SetTrialPaused(self, request, context):
        try:
            sim_time = await self.engine.set_trial_paused(request.trial_id, request.paused)
            return pb.SetTrialPausedResponse(ack=ack(True, "paused" if request.paused else "resumed"), sim_time=sim_time)
        except Exception as exc:
            return pb.SetTrialPausedResponse(ack=ack(False, str(exc)))

    async def StreamSimulationState(self, request, context):
        rate_hz = request.target_rate_hz or self.config.simulation.default_stream_rate_hz
        rate_hz = min(max(rate_hz, 1.0), self.config.simulation.max_stream_rate_hz)
        sleep_seconds = 1.0 / rate_hz

        while await self.engine.is_trial_active(request.trial_id):
            frame = await self.engine.get_latest_frame()
            if frame is not None and frame.trial_id == request.trial_id:
                yield frame_to_pb(
                    frame,
                    include_robot=request.include_robot,
                    include_objects=request.include_objects,
                    include_contacts=request.include_contacts,
                )
            await asyncio.sleep(sleep_seconds)

    async def StreamTaskEvents(self, request, context):
        while await self.engine.is_trial_active(request.trial_id):
            for event in await self.engine.drain_events(request.trial_id):
                yield event_to_pb(event)
            await asyncio.sleep(0.1)
