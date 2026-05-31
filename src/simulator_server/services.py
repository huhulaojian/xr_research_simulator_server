from __future__ import annotations

import asyncio
import contextlib

from simulator_server.config import AppConfig
from simulator_server.generated import research_simulation_pb2 as pb
from simulator_server.generated import research_simulation_pb2_grpc
from simulator_server.proto_convert import ack, frame_to_pb, message_to_dict, scene_config_to_pb
from simulator_server.runtime.base import SimulationRuntime


class ResearchSimulationServicer(
    research_simulation_pb2_grpc.ResearchSimulationServiceServicer
):
    def __init__(self, config: AppConfig, runtime: SimulationRuntime):
        self.config = config
        self.runtime = runtime
        self._active_trials: set[str] = set()

    async def LoadTask(self, request, context):
        try:
            scene = self.runtime.load_task(request.robot_type, request.task_type)
            return pb.LoadTaskResponse(ack=ack(True, "loaded"), scene_config=scene_config_to_pb(scene))
        except Exception as exc:
            return pb.LoadTaskResponse(ack=ack(False, str(exc)))

    async def ResetTrial(self, request, context):
        try:
            scene = self.runtime.reset_trial(
                message_to_dict(request.trial_context),
                request.random_seed,
            )
            return pb.ResetTrialResponse(ack=ack(True, "reset"), scene_config=scene_config_to_pb(scene))
        except Exception as exc:
            return pb.ResetTrialResponse(ack=ack(False, str(exc)))

    async def StartTrial(self, request, context):
        try:
            sim_time = self.runtime.start_trial(request.trial_id)
            self._active_trials.add(request.trial_id)
            return pb.StartTrialResponse(ack=ack(True, "started"), sim_time=sim_time)
        except Exception as exc:
            return pb.StartTrialResponse(ack=ack(False, str(exc)), sim_time=0.0)

    async def StopTrial(self, request, context):
        try:
            sim_time = self.runtime.stop_trial(request.trial_id, request.reason)
            self._active_trials.discard(request.trial_id)
            return pb.StopTrialResponse(ack=ack(True, "stopped"), sim_time=sim_time)
        except Exception as exc:
            return pb.StopTrialResponse(ack=ack(False, str(exc)), sim_time=0.0)

    async def StreamSimulationState(self, request, context):
        rate_hz = request.target_rate_hz or self.config.simulation.default_stream_rate_hz
        rate_hz = min(max(rate_hz, 1.0), self.config.simulation.max_stream_rate_hz)
        sleep_seconds = 1.0 / rate_hz

        while request.trial_id in self._active_trials:
            try:
                yield frame_to_pb(self.runtime.step(request.trial_id))
            except Exception:
                raise
            await asyncio.sleep(sleep_seconds)

    async def StreamTaskEvents(self, request, context):
        while request.trial_id in self._active_trials:
            with contextlib.suppress(asyncio.CancelledError):
                await asyncio.sleep(0.1)
