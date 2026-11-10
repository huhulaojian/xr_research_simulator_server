import asyncio
import itertools
import json
from types import SimpleNamespace

import pytest

from simulator_server.generated import research_simulation_pb2 as pb
from simulator_server.runtime.base import (
    ContactState, ObjectPoseState, PoseState, RobotJointState, SimulationFrame,
)
from simulator_server.services import ResearchSimulationServicer


class FrameEngine:
    def __init__(self):
        self.frame = SimulationFrame(
            trial_id="trial", sequence=8, sim_time=1.5, timestamp_utc_ms=12345,
            robot=RobotJointState(["joint"], [0.2], [0.1]),
            object_poses=[ObjectPoseState("block", PoseState((1, 2, 3), (0, 0, 0, 1)))],
            contacts=[ContactState("contact", "hand", "block", "", "block",
                                   (1, 2, 3), (0, 0, 1), 2.0)],
            task_state="running", task_payload={"remaining_seconds": 12.0},
        )

    async def is_trial_active(self, trial_id):
        return trial_id == self.frame.trial_id

    async def get_latest_frame(self):
        return self.frame


@pytest.mark.parametrize("robot,objects,contacts", itertools.product([False, True], repeat=3))
def test_subscription_flags_filter_wire_payload_without_changing_shared_frame(robot, objects, contacts):
    engine = FrameEngine()
    config = SimpleNamespace(simulation=SimpleNamespace(default_stream_rate_hz=60, max_stream_rate_hz=120))
    service = ResearchSimulationServicer(config, engine)

    async def receive(include_robot, include_objects, include_contacts):
        stream = service.StreamSimulationState(pb.StateStreamRequest(
            trial_id="trial", include_robot=include_robot, include_objects=include_objects,
            include_contacts=include_contacts,
        ), None)
        try:
            frame = await anext(stream)
            return pb.SimulationStateFrame.FromString(frame.SerializeToString())
        finally:
            await stream.aclose()

    selected = asyncio.run(receive(robot, objects, contacts))
    assert selected.HasField("robot") is robot
    assert len(selected.object_poses) == int(objects)
    assert len(selected.contacts) == int(contacts)
    assert selected.sequence == 8
    assert selected.sim_time == 1.5
    assert selected.timestamp_utc_ms == 12345
    assert selected.task_metrics.task_state == "running"
    assert json.loads(selected.task_metrics.payload_json)["remaining_seconds"] == 12
    # A different subscriber still receives the full engine state, including robot feedback.
    full = asyncio.run(receive(True, True, True))
    assert list(full.robot.joint_names) == ["joint"]
    assert list(full.robot.qpos) == pytest.approx([0.2])
    assert len(full.object_poses) == len(full.contacts) == 1
    assert engine.frame.robot.qpos == [0.2]
