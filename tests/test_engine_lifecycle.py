from types import SimpleNamespace

from simulator_server.control.command_buffer import CommandBuffer
from simulator_server.core.engine import SimulationEngine


class _Runtime:
    def __init__(self):
        self.started_trial_id = ""
        self.stopped = []

    def load_task(self, robot_type, task_type, task):
        raise NotImplementedError

    def reset_trial(self, trial_context, random_seed):
        raise NotImplementedError

    def start_trial(self, trial_id):
        self.started_trial_id = trial_id
        return 12.5

    def stop_trial(self, trial_id, reason):
        self.stopped.append((trial_id, reason))
        return 13.0

    def step(self, trial_id, command):
        raise NotImplementedError


def test_engine_forwards_trial_lifecycle_to_runtime():
    runtime = _Runtime()
    engine = SimulationEngine(
        SimpleNamespace(),
        runtime,
        CommandBuffer(["joint_a"], max_target_jump=1.0, command_timeout_sec=0.25),
    )

    assert engine.is_trial_active_sync("trial_a") is False

    start_time = _run(engine.start_trial("trial_a"))
    assert start_time == 12.5
    assert runtime.started_trial_id == "trial_a"
    assert engine.is_trial_active_sync("trial_a") is True

    stop_time = _run(engine.stop_trial("trial_a", "done"))
    assert stop_time == 13.0
    assert runtime.stopped == [("trial_a", "done")]
    assert engine.is_trial_active_sync("trial_a") is False


def _run(coro):
    import asyncio

    return asyncio.run(coro)


def test_physical_finger_profile_reaches_authoritative_frame_and_terminal_event():
    from simulator_server.runtime.base import SimulationFrame
    from simulator_server.tasks.base import TaskEventState
    profile = {"profile_id": "brainco_compliant_grasp_v1", "object_attachment": False,
               "peak_actuator_torque_nm": .4}
    engine = SimulationEngine(SimpleNamespace(), _Runtime(),
        CommandBuffer(["joint_a"], max_target_jump=1, command_timeout_sec=.25))
    engine.active_trial_id = "trial"
    engine.active_task = SimpleNamespace(evaluate=lambda: ("success", {"score": 1}),
        drain_events=lambda: [TaskEventState("success", payload={"score": 1})])
    frame = SimulationFrame("trial", 42, 1., 123, None, [], [], "running", {"finger_control": profile})
    engine._record_frame_locked(frame)
    assert engine.latest_frame.task_payload["finger_control"] == profile
    assert engine.latest_frame.task_payload["score"] == 1
    assert engine._events[-1].payload["finger_control"] == profile
