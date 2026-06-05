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
