import asyncio
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from simulator_server.config import load_config
from simulator_server.control.command_buffer import CommandBuffer
from simulator_server.core.engine import SimulationEngine
from simulator_server.robots.teleop_config import load_teleop_robot_config
from simulator_server.runtime.dm_control_runtime import DmControlRuntime
from simulator_server.viewer import CommandBufferPolicy, ViewerEnvironment


@pytest.mark.parametrize("timestep", [0.005, 0.01])
def test_loaded_physics_and_viewer_steps_use_configured_timestep(timestep):
    config = load_config("configs/simulator_server.yaml")
    config = replace(config, simulation=replace(
        config.simulation, timestep=timestep, physics_rate_hz=1 / timestep
    ))
    joints = load_teleop_robot_config(config.teleop_server).control_joint_names
    engine = SimulationEngine(
        config, DmControlRuntime(config),
        CommandBuffer(joints, max_target_jump=0.25, command_timeout_sec=0.25),
    )
    asyncio.run(engine.load_task("CASBOT_02_7DA", "empty"))
    environment = ViewerEnvironment(engine)
    assert environment.control_timestep() == pytest.approx(timestep)
    assert engine.runtime.physics.model.opt.timestep == pytest.approx(timestep)
    policy = CommandBufferPolicy(engine)
    environment.reset()
    for _ in range(10):
        environment.step(policy(None))
    assert engine.runtime.physics.data.time == pytest.approx(10 * timestep)
    assert np.isfinite(engine.runtime.physics.data.qpos).all()


@pytest.mark.parametrize("overrides", [
    {"timestep": 0}, {"timestep": float("nan")},
    {"physics_rate_hz": -1}, {"physics_rate_hz": float("inf")},
    {"physics_rate_hz": 500},
])
def test_invalid_or_mismatched_simulation_clocks_are_rejected(overrides):
    config = load_config("configs/simulator_server.yaml")
    with pytest.raises(ValueError, match="simulation\\."):
        replace(config.simulation, **overrides)


@pytest.mark.parametrize("rate_hz", [0, 200])
def test_headless_computation_time_does_not_accumulate_clock_drift(monkeypatch, rate_hz):
    starts, delays = _run_timed_steps(monkeypatch, [0.001, 0.002, 0.003, 0.001], rate_hz)
    assert starts == pytest.approx([0, 0.005, 0.010, 0.015])
    assert delays == pytest.approx([0.004, 0.003, 0.002, 0.004])


def test_headless_recovers_from_a_long_stall_without_a_catchup_burst(monkeypatch):
    starts, delays = _run_timed_steps(monkeypatch, [0.001, 0.026, 0.001, 0.001], 200)
    assert starts == pytest.approx([0, 0.005, 0.031, 0.036])
    assert delays == pytest.approx([0.004, 0, 0.004, 0.004])


def _run_timed_steps(monkeypatch, costs, rate_hz):
    clock = SimpleNamespace(now=0.0)
    clock.time = lambda: clock.now
    starts, delays = [], []
    engine = SimulationEngine(
        SimpleNamespace(simulation=SimpleNamespace(physics_rate_hz=rate_hz, timestep=0.005)),
        SimpleNamespace(),
        CommandBuffer(["joint_a"], max_target_jump=1, command_timeout_sec=0.25),
    )
    engine.current_scene = object()

    def step():
        starts.append(clock.now)
        clock.now += costs[len(starts) - 1]

    async def sleep(delay):
        delays.append(delay)
        clock.now += delay
        if len(delays) == len(costs):
            raise asyncio.CancelledError

    monkeypatch.setattr(engine, "_step_locked", step)
    monkeypatch.setattr(asyncio, "get_running_loop", lambda: clock)
    monkeypatch.setattr(asyncio, "sleep", sleep)
    with pytest.raises(asyncio.CancelledError):
        asyncio.run(engine._run_loop())
    return starts, delays
