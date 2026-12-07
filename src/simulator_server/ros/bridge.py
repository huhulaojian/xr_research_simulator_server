from __future__ import annotations

import math
import json
import threading
from typing import Any

from loguru import logger

from simulator_server.config import RosConfig
from simulator_server.control.command_buffer import CommandBuffer
from simulator_server.core.engine import SimulationEngine
from simulator_server.robots.robot_config import load_robot_config
from simulator_server.ros.state_message import simulation_state_payload


class RosBridge:
    def __init__(
        self,
        config: RosConfig,
        command_buffer: CommandBuffer,
        engine: SimulationEngine,
    ):
        self.config = config
        self.command_buffer = command_buffer
        self.engine = engine
        self._fake_base_joint_names = set(config.fake_base_joint_names)
        collisions = self._fake_base_joint_names.intersection(command_buffer.control_joint_names)
        if collisions:
            raise ValueError(
                f"Fake base pseudo-joints collide with control joints: {sorted(collisions)}"
            )
        self._rclpy: Any | None = None
        self._node: Any | None = None
        self._executor: Any | None = None
        self._thread: threading.Thread | None = None
        self._joint_state_publisher: Any | None = None
        self._robot_feedback_publishers: dict[str, list[tuple[Any, list[str] | None]]] = {}
        self._motion_status_publisher: Any | None = None
        self._simulation_state_publisher: Any | None = None
        self._last_simulation_frame = None

    def start(self) -> None:
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from sensor_msgs.msg import JointState
            from crb_ros_msg.msg import UpperJointData
            from std_msgs.msg import String
            from std_srvs.srv import SetBool
        except ImportError:
            if self.config.require_ros:
                raise
            return

        self._rclpy = rclpy
        if not rclpy.ok():
            rclpy.init()

        self._node = rclpy.create_node("xr_research_simulator_server")
        self._joint_state_publisher = self._node.create_publisher(
            JointState,
            self.config.joint_states_topic,
            10,
        )
        publishers_by_topic = {self.config.joint_states_topic: self._joint_state_publisher}
        for robot_type in self.engine.config.robot_assets:
            robot_config = load_robot_config(self.engine.config, robot_type)
            feedback_publishers = []
            for topic, joint_names in robot_config.joint_state_topics.items():
                if topic == self.config.joint_states_topic:
                    if joint_names is not None:
                        raise ValueError("The primary joint_states_topic must publish all joints")
                    continue
                if topic not in publishers_by_topic:
                    publishers_by_topic[topic] = self._node.create_publisher(JointState, topic, 10)
                feedback_publishers.append((publishers_by_topic[topic], joint_names))
            self._robot_feedback_publishers[robot_type] = feedback_publishers
        self._node.create_subscription(
            UpperJointData,
            self.config.joint_data_topic,
            self._handle_joint_data,
            10,
        )
        self._node.create_subscription(
            JointState,
            self.config.fake_joint_data_topic,
            self._handle_fake_joint_data,
            10,
        )
        self._node.create_service(
            SetBool,
            self.config.teleoperation_switch_service,
            self._handle_switch_teleoperation,
        )
        self._node.create_service(
            SetBool,
            self.config.fake_teleoperation_switch_service,
            self._handle_switch_teleoperation,
        )
        publish_period = 1.0 / self.config.joint_state_rate_hz
        self._node.create_timer(publish_period, self._publish_joint_states)
        self._motion_status_publisher = self._node.create_publisher(
            String, self.config.motion_status_topic, 10
        )
        self._node.create_timer(
            1.0 / self.config.motion_status_rate_hz, self._publish_motion_status
        )
        self._publish_motion_status()
        self._simulation_state_publisher = self._node.create_publisher(String, self.config.simulation_state_topic, 10)
        self._node.create_timer(1.0 / self.config.simulation_state_rate_hz, self._publish_simulation_state)

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._thread = threading.Thread(
            target=self._executor.spin,
            name="simulator_ros_bridge",
            daemon=True,
        )
        self._thread.start()

    def stop(self) -> None:
        if self._executor is not None:
            self._executor.shutdown()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._node is not None:
            self._node.destroy_node()
        if self._rclpy is not None and self._rclpy.ok():
            self._rclpy.shutdown()

    def _handle_switch_teleoperation(self, request, response):
        try:
            self.engine.set_teleoperation_enabled(bool(request.data))
        except (RuntimeError, ValueError) as exc:
            response.success = False
            response.message = str(exc)
            return response
        response.success = True
        response.message = (
            "teleoperation enabled" if request.data else "teleoperation disabled"
        )
        self._publish_motion_status()
        return response

    def _publish_motion_status(self) -> None:
        if self._motion_status_publisher is None:
            return
        from std_msgs.msg import String

        enabled = self.command_buffer.snapshot().teleoperation_enabled
        message = String()
        message.data = f"mode: {'UPPER_BODY_DEBUG' if enabled else 'IDLE'}"
        self._motion_status_publisher.publish(message)

    def _handle_joint_data(self, message) -> None:
        self.engine.submit_joint_command(
            list(message.name),
            [float(value) for value in message.position],
        )

    def _handle_fake_joint_data(self, message) -> None:
        # Validate the complete wire frame before removing fixed-base channels.
        # Otherwise malformed or duplicate pseudo-joints could disappear here.
        names = list(message.name)
        positions = [float(value) for value in message.position]
        if (
            len(names) != len(positions)
            or len(names) != len(set(names))
            or any(not math.isfinite(value) for value in positions)
        ):
            logger.warning("Rejected malformed fake-joints command")
            # Preserve the rejection in admission evidence as well. Otherwise
            # an earlier fresh valid frame could incorrectly confirm recovery.
            self.engine.submit_joint_command(names, positions)
            return
        joint_names = []
        joint_positions = []
        for name, position in zip(names, positions, strict=True):
            if name not in self._fake_base_joint_names:
                joint_names.append(name)
                joint_positions.append(position)
        self.engine.submit_joint_command(joint_names, joint_positions)

    def _publish_joint_states(self) -> None:
        if self._joint_state_publisher is None or self._node is None:
            return
        feedback = self.engine.get_joint_feedback_sync()
        if feedback is None:
            return
        robot_type, robot_state = feedback

        from sensor_msgs.msg import JointState

        message = JointState()
        message.header.stamp = self._node.get_clock().now().to_msg()
        message.name = list(robot_state.joint_names)
        message.position = [float(value) for value in robot_state.qpos]
        message.velocity = [float(value) for value in robot_state.qvel]
        self._joint_state_publisher.publish(message)
        indices_by_name = {name: index for index, name in enumerate(message.name)}
        for publisher, joint_names in self._robot_feedback_publishers.get(robot_type, []):
            if joint_names is None:
                publisher.publish(message)
                continue
            indices = [indices_by_name[name] for name in joint_names]
            split_message = JointState()
            split_message.header.stamp = message.header.stamp
            split_message.name = list(joint_names)
            split_message.position = [message.position[index] for index in indices]
            split_message.velocity = [message.velocity[index] for index in indices]
            publisher.publish(split_message)

    def _publish_simulation_state(self) -> None:
        if self._simulation_state_publisher is None:
            return
        frame = self.engine.get_latest_frame_sync()
        if frame is None or not frame.trial_id:
            return
        key = (frame.trial_id, frame.sequence)
        if key == self._last_simulation_frame:
            return
        from std_msgs.msg import String
        message = String()
        try:
            message.data = json.dumps(simulation_state_payload(frame), separators=(",", ":"), allow_nan=False)
        except (TypeError, ValueError) as error:
            # An invalid observation must not stop the ROS executor's command callbacks.
            logger.warning("Skipping invalid simulation state observation: {}", error)
            return
        self._simulation_state_publisher.publish(message)
        self._last_simulation_frame = key
