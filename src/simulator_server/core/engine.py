from __future__ import annotations

import asyncio
import contextlib
import threading
from collections import deque
from typing import Any

from loguru import logger

from simulator_server.config import AppConfig
from simulator_server.control.command_buffer import CommandBuffer
from simulator_server.core.events import SimulationEvent, utc_now_ms
from simulator_server.robots.robot_config import load_robot_config
from simulator_server.runtime.base import (
    RobotJointState, SceneConfigState, SimulationFrame, SimulationRuntime,
)
from simulator_server.tasks.base import TASK_RUNNING, TaskAdapter
from simulator_server.tasks.config import load_task_config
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
        self._scene_revision = 0
        self._command_rejection_logged = False

    def acquisition_asset_manifest(self):
        from simulator_server.acquisition_assets import source_manifest
        with self._lock:
            if self.current_scene is None or self.active_task is None:
                raise RuntimeError("Load and reset a task before reporting asset files")
            return source_manifest(self.config, self.current_scene, self.active_task.task_config)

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
            self._require_teleoperation_disabled_locked()
            scene = self.runtime.load_task(robot_type, task_type, task)
            self.active_task = task
            self.current_scene = scene
            self.latest_frame = None
            self._reset_command_buffer_locked()
            self._scene_revision += 1
            logger.info("Loaded task {} with robot {}", task_type, robot_type)
            return scene

    async def reset_trial(
        self,
        trial_context: dict[str, Any],
        random_seed: int,
    ) -> SceneConfigState:
        task_type = trial_context.get("task_type", "")
        with self._lock:
            self._require_teleoperation_disabled_locked()
            if self.active_task is None or self.active_task.task_type != task_type:
                task_config = self._task_config(task_type)
                self.active_task = create_task_adapter(task_type, task_config)
            if self.current_scene is None:
                self.current_scene = self.runtime.load_task(
                    trial_context.get("robot_type", ""),
                    task_type,
                    self.active_task,
                )
            self.active_task.reset(trial_context, random_seed)
            scene = self.runtime.reset_trial(trial_context, random_seed)
            self.current_scene = scene
            self.latest_frame = None
            self._reset_command_buffer_locked()
            return scene

    def set_teleoperation_enabled(self, enabled: bool) -> None:
        with self._lock:
            if enabled and not self.command_buffer.snapshot().teleoperation_enabled:
                if self.current_scene is None:
                    raise RuntimeError("Load a robot scene before enabling teleoperation")
                self._reset_command_buffer_locked(teleoperation_enabled=True)
            else:
                self.command_buffer.set_teleoperation_enabled(enabled)

    def _require_teleoperation_disabled_locked(self) -> None:
        if self.command_buffer.snapshot().teleoperation_enabled:
            raise RuntimeError("Stop teleoperation before loading or resetting a scene")

    def _reset_command_buffer_locked(self, *, teleoperation_enabled: bool = False) -> None:
        robot_config = load_robot_config(self.config, self.current_scene.robot_type)
        state = self.runtime.hold_current_position()
        if teleoperation_enabled and state is None:
            raise RuntimeError("Robot physics is unavailable; cannot enable teleoperation")
        positions = None
        if state is not None:
            measured = dict(zip(state.joint_names, state.qpos, strict=True))
            positions = [measured[name] for name in robot_config.control_joint_names]
        self.command_buffer.reset(
            positions,
            teleoperation_enabled=teleoperation_enabled,
            control_joint_names=robot_config.control_joint_names,
            allow_partial_commands=robot_config.allow_partial_commands,
            discrete_joint_names=robot_config.discrete_joint_names,
        )
        self._command_rejection_logged = False

    def submit_joint_command(self, joint_names: list[str], positions: list[float]) -> bool:
        # Serialize ROS admission with measured-pose reanchoring and resume checks.
        with self._lock:
            accepted = self.command_buffer.submit(joint_names, positions)
            if not accepted and not self._command_rejection_logged:
                logger.warning("Simulator rejected joint command: {}",
                               self.command_buffer.snapshot().last_reject_reason)
            self._command_rejection_logged = not accepted
            return accepted

    def _command_admission_locked(self) -> dict[str, Any]:
        command = self.command_buffer.snapshot()
        if not command.teleoperation_enabled:
            state = "disabled"
        elif command.last_reject_reason:
            state = "rejected"
        elif command.last_received_monotonic is None:
            state = "awaiting_command"
        elif command.stale:
            state = "stale"
        else:
            state = "accepted"
        return {"schema_version": "simulation_command_admission_v1", "state": state,
                "last_reject_reason": command.last_reject_reason}

    async def start_trial(self, trial_id: str) -> float:
        with self._lock:
            self.active_trial_id = trial_id
            sim_time = self.runtime.start_trial(trial_id)
            if self.active_task is not None:
                self.active_task.start_trial(sim_time)
            return sim_time

    async def stop_trial(self, trial_id: str, reason: str) -> float:
        with self._lock:
            sim_time = self.runtime.stop_trial(trial_id, reason)
            if self.active_task is not None:
                self.active_task.stop_trial(sim_time, reason)
            if trial_id == self.active_trial_id:
                self.active_trial_id = ""
            return sim_time

    async def set_trial_paused(self, trial_id: str, paused: bool) -> float:
        with self._lock:
            if not trial_id or trial_id != self.active_trial_id or self.active_task is None:
                raise ValueError("No matching active trial")
            if self.latest_frame is None:
                raise ValueError("Wait for the first simulation frame before pausing")
            if self.active_task.task_state != TASK_RUNNING:
                raise ValueError("Only a running task can pause or resume")
            sim_time = self.latest_frame.sim_time
            if paused and not self.active_task.is_paused:
                enabled = self.command_buffer.snapshot().teleoperation_enabled
                # This is a trusted measured-pose hold, never an external command
                # exception to max_target_jump. Reset also clears admission evidence.
                self._reset_command_buffer_locked(teleoperation_enabled=enabled)
                logger.info("Trial {} paused; command targets reanchored to measured pose", trial_id)
            elif not paused and self.active_task.is_paused:
                admission = self._command_admission_locked()
                if admission["state"] != "accepted":
                    raise RuntimeError(
                        f"Cannot resume trial: simulator command admission is {admission['state']}"
                        + (f": {admission['last_reject_reason']}" if admission["last_reject_reason"] else "")
                    )
                logger.info("Trial {} resume confirmed: fresh joint command accepted", trial_id)
            self.active_task.set_paused(sim_time, paused)
            return sim_time

    async def get_latest_frame(self) -> SimulationFrame | None:
        return self.get_latest_frame_sync()

    def get_latest_frame_sync(self) -> SimulationFrame | None:
        with self._lock:
            return self.latest_frame

    def get_joint_feedback_sync(self) -> tuple[str, RobotJointState] | None:
        with self._lock:
            if (
                self.current_scene is None or self.latest_frame is None
                or self.latest_frame.robot is None
            ):
                return None
            return self.current_scene.robot_type, self.latest_frame.robot

    def action_from_latest_command_sync(self):
        with self._lock:
            return self.runtime.action_from_command(self.command_buffer.snapshot())

    def action_spec_sync(self):
        with self._lock:
            return self.runtime.action_spec()

    def reset_environment_sync(self):
        with self._lock:
            self._require_teleoperation_disabled_locked()
            time_step = self.runtime.reset_environment()
            self.latest_frame = None
            self._reset_command_buffer_locked()
            return time_step

    def scene_revision_sync(self) -> int:
        with self._lock:
            return self._scene_revision

    def mark_scene_reloaded_sync(self) -> None:
        with self._lock:
            self._reset_command_buffer_locked()
            self._scene_revision += 1

    def step_action_sync(self, action):
        with self._lock:
            if self.current_scene is None:
                return None
            time_step, frame = self.runtime.step_action(self.active_trial_id, action)
            self._record_frame_locked(frame)
            return time_step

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
        period = 1.0 / rate_hz if rate_hz > 0 else self.config.simulation.timestep
        loop = asyncio.get_running_loop()
        deadline = loop.time()
        while True:
            with self._lock:
                if self.current_scene is not None:
                    self._step_locked()
            deadline += period
            now = loop.time()
            if now - deadline >= period:
                # Discard a long scheduling backlog rather than burst through
                # old deadlines after scene loading or sustained overload.
                deadline = now
            # Account for physics cost and timer overshoot; always yield so
            # RPCs and cancellation remain responsive even when overloaded.
            await asyncio.sleep(max(0.0, deadline - now))

    def _step_locked(self) -> None:
        command = self.command_buffer.snapshot()
        frame = self.runtime.step(self.active_trial_id, command)
        self._record_frame_locked(frame)

    def _record_frame_locked(self, frame: SimulationFrame) -> None:
        if self.active_task is not None:
            task_state, task_payload = self.active_task.evaluate()
            frame = SimulationFrame(
                trial_id=frame.trial_id,
                sequence=frame.sequence,
                sim_time=frame.sim_time,
                timestamp_utc_ms=frame.timestamp_utc_ms,
                robot=frame.robot,
                object_poses=frame.object_poses,
                contacts=frame.contacts,
                task_state=task_state,
                task_payload={**task_payload, **frame.task_payload,
                              "command_admission": self._command_admission_locked()},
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
                        payload={**task_event.payload, **frame.task_payload},
                    )
                )
        self.latest_frame = frame

    def _task_config(self, task_type: str) -> dict[str, Any]:
        registry = self.config.tasks.get("registry") or {}
        if task_type not in registry:
            raise ValueError(f"Unknown task_type: {task_type}")
        return load_task_config(
            self.config.simulation.asset_root,
            task_type,
            registry[task_type],
        )
