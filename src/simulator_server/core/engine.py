from __future__ import annotations

import asyncio
import contextlib
import threading
from collections import deque
from typing import Any

from simulator_server.config import AppConfig
from simulator_server.control.command_buffer import CommandBuffer
from simulator_server.core.events import SimulationEvent, utc_now_ms
from simulator_server.runtime.base import SceneConfigState, SimulationFrame, SimulationRuntime
from simulator_server.tasks.base import TaskAdapter
from simulator_server.tasks.registry import create_task_adapter


class SimulationEngine:
    def __init__(
        self,
        config: AppConfig,
        runtime: SimulationRuntime,
        command_buffer: CommandBuffer,
    ):
        self.config = config
        self.runtime = runtime
        self.command_buffer = command_buffer
        self.active_trial_id = ""
        self.active_task: TaskAdapter | None = None
        self.latest_frame: SimulationFrame | None = None
        self.current_scene: SceneConfigState | None = None
        self._lock = threading.RLock()
        self._loop_task: asyncio.Task[None] | None = None
        self._events: deque[SimulationEvent] = deque(maxlen=1000)

    async def start(self) -> None:
        if self._loop_task is None:
            self._loop_task = asyncio.create_task(self._run_loop())

    async def stop(self) -> None:
        if self._loop_task is None:
            return
        self._loop_task.cancel()
        with contextlib.suppress(asyncio.CancelledError):
            await self._loop_task
        self._loop_task = None

    async def load_task(self, robot_type: str, task_type: str) -> SceneConfigState:
        task_config = self._task_config(task_type)
        task = create_task_adapter(task_type, task_config)
        with self._lock:
            scene = self.runtime.load_task(robot_type, task_type)
            self.active_task = task
            self.current_scene = scene
            self.latest_frame = None
            return scene

    async def reset_trial(
        self,
        trial_context: dict[str, Any],
        random_seed: int,
    ) -> SceneConfigState:
        task_type = trial_context.get("task_type", "")
        with self._lock:
            if self.active_task is None or self.active_task.task_type != task_type:
                task_config = self._task_config(task_type)
                self.active_task = create_task_adapter(task_type, task_config)
            self.active_task.reset(trial_context, random_seed)
            scene = self.runtime.reset_trial(trial_context, random_seed)
            self.current_scene = scene
            self.latest_frame = None
            return scene

    async def start_trial(self, trial_id: str) -> float:
        with self._lock:
            self.active_trial_id = trial_id
            return self.latest_frame.sim_time if self.latest_frame is not None else 0.0

    async def stop_trial(self, trial_id: str, reason: str) -> float:
        with self._lock:
            sim_time = self.latest_frame.sim_time if self.latest_frame is not None else 0.0
            if trial_id == self.active_trial_id:
                self.active_trial_id = ""
            return sim_time

    async def get_latest_frame(self) -> SimulationFrame | None:
        return self.get_latest_frame_sync()

    def get_latest_frame_sync(self) -> SimulationFrame | None:
        with self._lock:
            return self.latest_frame

    async def is_trial_active(self, trial_id: str) -> bool:
        return self.is_trial_active_sync(trial_id)

    def is_trial_active_sync(self, trial_id: str) -> bool:
        with self._lock:
            return self.active_trial_id == trial_id

    async def drain_events(self, trial_id: str) -> list[SimulationEvent]:
        with self._lock:
            events = [event for event in self._events if event.trial_id == trial_id]
            self._events = deque(
                (event for event in self._events if event.trial_id != trial_id),
                maxlen=self._events.maxlen,
            )
            return events

    async def _run_loop(self) -> None:
        rate_hz = self.config.simulation.physics_rate_hz
        sleep_seconds = 1.0 / rate_hz if rate_hz > 0 else self.config.simulation.timestep
        while True:
            with self._lock:
                if self.current_scene is not None:
                    self._step_locked()
            await asyncio.sleep(sleep_seconds)

    def _step_locked(self) -> None:
        command = self.command_buffer.snapshot()
        if self.active_task is not None:
            self.active_task.before_step({"command": command})

        if command.target_positions is not None:
            self.runtime.set_joint_position_targets(
                self.command_buffer.control_joint_names,
                command.target_positions,
            )

        frame = self.runtime.step(self.active_trial_id)
        if self.active_task is not None:
            self.active_task.after_step(frame)
            task_state, task_payload = self.active_task.evaluate(frame)
            frame = SimulationFrame(
                trial_id=frame.trial_id,
                sequence=frame.sequence,
                sim_time=frame.sim_time,
                timestamp_utc_ms=frame.timestamp_utc_ms,
                robot=frame.robot,
                object_poses=frame.object_poses,
                contacts=frame.contacts,
                task_state=task_state,
                task_payload=task_payload,
            )
            for task_event in self.active_task.drain_events():
                self._events.append(
                    SimulationEvent(
                        trial_id=self.active_trial_id,
                        sequence=frame.sequence,
                        sim_time=frame.sim_time,
                        timestamp_utc_ms=utc_now_ms(),
                        event_type=task_event.event_type,
                        reason=task_event.reason,
                        actor_id=task_event.actor_id,
                        target_object_id=task_event.target_object_id,
                        payload=task_event.payload,
                    )
                )
        self.latest_frame = frame

    def _task_config(self, task_type: str) -> dict[str, Any]:
        registry = self.config.tasks.get("registry") or {}
        if task_type not in registry:
            raise ValueError(f"Unknown task_type: {task_type}")
        return registry[task_type] or {}
