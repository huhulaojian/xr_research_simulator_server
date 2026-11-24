from __future__ import annotations

import math
import threading
import time

from simulator_server.control.command import CommandBufferSnapshot, JointPositionCommand


class CommandBuffer:
    def __init__(
        self,
        control_joint_names: list[str],
        *,
        max_target_jump: float,
        command_timeout_sec: float,
        require_names: bool = True,
    ):
        if not control_joint_names:
            raise ValueError("control_joint_names must not be empty")
        self.control_joint_names = list(control_joint_names)
        self._joint_index = {name: index for index, name in enumerate(self.control_joint_names)}
        self.max_target_jump = max_target_jump
        self.command_timeout_sec = command_timeout_sec
        self.require_names = require_names
        self._target_positions: list[float] | None = None
        self._last_received_monotonic: float | None = None
        self._teleoperation_enabled = False
        self._last_reject_reason = ""
        self._allow_partial_commands = False
        self._discrete_joint_names: frozenset[str] = frozenset()
        self._lock = threading.Lock()

    def set_teleoperation_enabled(self, enabled: bool) -> None:
        with self._lock:
            self._teleoperation_enabled = enabled

    def reset(
        self,
        hold_positions: list[float] | None = None,
        *,
        teleoperation_enabled: bool = False,
        control_joint_names: list[str] | None = None,
        allow_partial_commands: bool = False,
        discrete_joint_names: list[str] | None = None,
    ) -> None:
        """Discard previous commands and optionally seed a measured-position hold."""
        with self._lock:
            next_joint_names = self.control_joint_names if control_joint_names is None else control_joint_names
            discrete_names = [] if discrete_joint_names is None else discrete_joint_names
            if (
                any(not isinstance(name, str) or name not in next_joint_names for name in discrete_names)
                or len(set(discrete_names)) != len(discrete_names)
            ):
                raise ValueError("discrete_joint_names must be unique configured control joints")
            if control_joint_names is not None:
                if not control_joint_names:
                    raise ValueError("control_joint_names must not be empty")
                self.control_joint_names = list(control_joint_names)
                self._joint_index = {
                    name: index for index, name in enumerate(self.control_joint_names)
                }
            self._allow_partial_commands = allow_partial_commands
            self._discrete_joint_names = frozenset(discrete_names)
            self._target_positions = None
            if hold_positions is not None:
                command = self._validate_and_order(
                    self.control_joint_names, hold_positions, time.monotonic()
                )
                hold_positions = command.positions
            self._target_positions = hold_positions
            self._last_received_monotonic = None
            self._last_reject_reason = ""
            self._teleoperation_enabled = teleoperation_enabled

    def submit(
        self,
        joint_names: list[str],
        positions: list[float],
        *,
        now: float | None = None,
    ) -> bool:
        now = time.monotonic() if now is None else now
        with self._lock:
            try:
                command = self._validate_and_order(joint_names, positions, now)
            except ValueError as exc:
                self._last_reject_reason = str(exc)
                return False

            if not self._teleoperation_enabled:
                self._last_reject_reason = "teleoperation is disabled"
                return False

            if self._target_positions is not None:
                max_delta = max(
                    (abs(new - old)
                     for name, new, old in zip(self.control_joint_names, command.positions, self._target_positions, strict=True)
                     if name not in self._discrete_joint_names),
                    default=0.0,
                )
                if max_delta > self.max_target_jump:
                    self._last_reject_reason = (
                        f"target jump {max_delta:.6f} exceeds limit {self.max_target_jump:.6f}"
                    )
                    return False

            self._target_positions = command.positions
            self._last_received_monotonic = command.received_monotonic
            self._last_reject_reason = ""
            return True

    def snapshot(self, *, now: float | None = None) -> CommandBufferSnapshot:
        now = time.monotonic() if now is None else now
        with self._lock:
            stale = False
            if self._last_received_monotonic is not None:
                stale = now - self._last_received_monotonic > self.command_timeout_sec
            return CommandBufferSnapshot(
                target_positions=list(self._target_positions)
                if self._target_positions is not None
                else None,
                stale=stale,
                teleoperation_enabled=self._teleoperation_enabled,
                last_received_monotonic=self._last_received_monotonic,
                last_reject_reason=self._last_reject_reason,
            )

    def _validate_and_order(
        self,
        joint_names: list[str],
        positions: list[float],
        received_monotonic: float,
    ) -> JointPositionCommand:
        if self.require_names and not joint_names:
            raise ValueError("joint command must include names")
        if len(joint_names) != len(positions):
            raise ValueError(
                f"joint names length {len(joint_names)} does not match positions length "
                f"{len(positions)}"
            )
        if len(joint_names) != len(set(joint_names)):
            raise ValueError("joint command contains duplicate names")

        can_hold_missing = self._allow_partial_commands and self._target_positions is not None
        ordered = (
            list(self._target_positions) if can_hold_missing
            else [0.0] * len(self.control_joint_names)
        )
        provided = set()
        for name, position in zip(joint_names, positions, strict=True):
            if name not in self._joint_index:
                raise ValueError(f"unknown joint name: {name}")
            if not math.isfinite(position):
                raise ValueError(f"non-finite joint position for {name}: {position!r}")
            ordered[self._joint_index[name]] = float(position)
            provided.add(name)

        missing = [name for name in self.control_joint_names if name not in provided]
        if missing and not can_hold_missing:
            raise ValueError(f"joint command missing control joints: {missing}")

        return JointPositionCommand(
            joint_names=list(self.control_joint_names),
            positions=ordered,
            received_monotonic=received_monotonic,
        )
