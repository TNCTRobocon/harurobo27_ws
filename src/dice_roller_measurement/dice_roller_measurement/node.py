#!/usr/bin/env python3
"""Independent event and timing recorder for dice_roller actions and CAN traffic."""

import csv
import math
import os
import struct
import time
import uuid
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Dict, Optional

import rclpy
from action_msgs.msg import GoalStatusArray, GoalStatus
from can_msgs.msg import Frame
from dice_roller.action._execute import Execute_FeedbackMessage
from dice_roller.action._expand import Expand_FeedbackMessage
from rclpy.node import Node
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)


STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: "UNKNOWN",
    GoalStatus.STATUS_ACCEPTED: "ACCEPTED",
    GoalStatus.STATUS_EXECUTING: "EXECUTING",
    GoalStatus.STATUS_CANCELING: "CANCELING",
    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
    GoalStatus.STATUS_CANCELED: "CANCELED",
    GoalStatus.STATUS_ABORTED: "ABORTED",
}

EXECUTE_PHASES = {
    0: "idle",
    1: "expand",
    2: "close_gripper",
    3: "lift",
    4: "rotate",
    5: "front_lift",
    6: "front_open_gripper",
    7: "back_start_service",
    8: "back_open_gripper",
    9: "back_end_service",
    10: "cleanup_end_service",
    11: "back_lift",
    12: "none_lift_0",
    13: "none_open_gripper",
    14: "gripper_close_wait",
}

SUMMARY_FIELDS = [
    "action_type", "goal_uuid", "terminal_status", "start_basis",
    "first_observed_at", "goal_accepted_observed_at",
    "first_feedback_observed_at", "terminal_observed_at",
    "action_total_from_first_observation_ms",
    "action_total_from_goal_accepted_observation_ms",
    "accepted_to_first_feedback_ms",
    "first_gripper_close_tx_at", "gripper_closed_feedback_at",
    "first_lift_target_tx_at", "first_lift_motion_at",
    "first_lift_target_in_tolerance_at",
    "rotation_phase_observed_at", "first_rotation_target_tx_at",
    "first_rotation_motion_at", "first_rotation_target_in_tolerance_at",
    "lift_target_to_motion_ms", "lift_target_to_reached_ms",
    "lift_reached_to_rotation_phase_ms",
    "rotation_phase_to_can_tx_ms", "rotation_can_tx_to_motion_ms",
    "rotation_motion_to_reached_ms",
    "rotation_tolerance_deg", "lift_position_tolerance_mm",
    "tolerance_source", "rotation_motion_threshold_deg", "lift_motion_threshold_mm",
    "phase_1_expand_ms", "phase_2_close_gripper_ms", "phase_3_lift_ms",
    "phase_4_rotate_ms", "phase_5_front_lift_ms", "phase_6_front_open_gripper_ms",
    "phase_7_back_start_service_ms", "phase_8_back_open_gripper_ms",
    "phase_9_back_end_service_ms", "phase_10_cleanup_end_service_ms",
    "phase_11_back_lift_ms", "phase_12_none_lift_0_ms",
    "phase_13_none_open_gripper_ms", "phase_14_gripper_close_wait_ms",
    "events_file",
]


@dataclass
class AxisStage:
    target: Optional[float] = None
    baseline: Optional[float] = None
    target_tx_ns: Optional[int] = None
    motion_ns: Optional[int] = None
    reached_ns: Optional[int] = None


@dataclass
class ActionSession:
    action_type: str
    goal_uuid: str
    event_path: Path
    event_file: object
    event_writer: object
    first_observed_system_ns: int
    first_observed_steady_ns: int
    start_basis: str
    accepted_system_ns: Optional[int] = None
    accepted_steady_ns: Optional[int] = None
    executing_system_ns: Optional[int] = None
    executing_steady_ns: Optional[int] = None
    first_feedback_system_ns: Optional[int] = None
    first_feedback_steady_ns: Optional[int] = None
    terminal_system_ns: Optional[int] = None
    terminal_steady_ns: Optional[int] = None
    terminal_status: str = ""
    last_status: Optional[int] = None
    last_phase: Optional[int] = None
    phase_first_steady_ns: Dict[int, int] = field(default_factory=dict)
    first_can_tx_steady_ns: Dict[int, int] = field(default_factory=dict)
    axis_stages: Dict[int, AxisStage] = field(default_factory=dict)
    first_gripper_close_tx_ns: Optional[int] = None
    gripper_closed_feedback_ns: Optional[int] = None
    gripper_expected_state: Optional[int] = None
    markers_system_ns: Dict[str, int] = field(default_factory=dict)
    markers_steady_ns: Dict[str, int] = field(default_factory=dict)
    phase_history: list = field(default_factory=list)
    rotation_tolerance_snapshot: float = 2.0
    lift_tolerance_snapshot: float = 3.0
    tolerance_source_snapshot: str = "measurement_yaml_fallback"
    rotation_motion_threshold_snapshot: float = 0.5
    lift_motion_threshold_snapshot: float = 1.0


class DiceRollerMeasurementNode(Node):
    def __init__(self):
        super().__init__("dice_roller_measurement")

        self.declare_parameter("execute_status_topic", "/dice_roller/execute/_action/status")
        self.declare_parameter("execute_feedback_topic", "/dice_roller/execute/_action/feedback")
        self.declare_parameter("expand_status_topic", "/dice_roller/expand/_action/status")
        self.declare_parameter("expand_feedback_topic", "/dice_roller/expand/_action/feedback")
        self.declare_parameter("can_rx_topic", "/can_rx")
        self.declare_parameter("can_tx_topic", "/can_tx")
        self.declare_parameter("controller_node_name", "/dice_roller_node")
        self.declare_parameter("output_directory", "~/.ros/dice_roller_measurement")
        self.declare_parameter("parameter_query_period_sec", 1.0)
        self.declare_parameter("rotation_motion_threshold_deg", 0.5)
        self.declare_parameter("lift_motion_threshold_mm", 1.0)
        self.declare_parameter("fallback_rotation_tolerance_deg", 2.0)
        self.declare_parameter("fallback_lift_position_tolerance_mm", 3.0)

        self.execute_status_topic = str(self.get_parameter("execute_status_topic").value)
        self.execute_feedback_topic = str(self.get_parameter("execute_feedback_topic").value)
        self.expand_status_topic = str(self.get_parameter("expand_status_topic").value)
        self.expand_feedback_topic = str(self.get_parameter("expand_feedback_topic").value)
        self.can_rx_topic = str(self.get_parameter("can_rx_topic").value)
        self.can_tx_topic = str(self.get_parameter("can_tx_topic").value)
        controller_node_name = str(self.get_parameter("controller_node_name").value)
        output_directory = str(self.get_parameter("output_directory").value)
        self.output_directory = Path(os.path.expandvars(output_directory)).expanduser()
        self.events_directory = self.output_directory / "events"
        self.output_directory.mkdir(parents=True, exist_ok=True)
        self.events_directory.mkdir(parents=True, exist_ok=True)
        self.summary_path = self.output_directory / "summary.csv"

        self.rotation_motion_threshold = float(
            self.get_parameter("rotation_motion_threshold_deg").value)
        self.lift_motion_threshold = float(
            self.get_parameter("lift_motion_threshold_mm").value)
        self.rotation_tolerance = float(
            self.get_parameter("fallback_rotation_tolerance_deg").value)
        self.lift_tolerance = float(
            self.get_parameter("fallback_lift_position_tolerance_mm").value)

        if self.rotation_motion_threshold <= 0.0 or self.lift_motion_threshold <= 0.0:
            raise ValueError("Motion detection thresholds must be greater than zero")
        if self.rotation_tolerance < 0.0 or self.lift_tolerance < 0.0:
            raise ValueError("Fallback tolerances must be non-negative")

        self.sessions: Dict[str, ActionSession] = {}
        self.latest_feedback: Dict[int, float] = {}
        self.latest_gripper_state: Optional[int] = None
        self.parameter_request_pending = False
        self.parameter_values_loaded = False
        self.tolerance_source = "measurement_yaml_fallback"

        status_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        feedback_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        can_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=500,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.create_subscription(
            GoalStatusArray, self.execute_status_topic,
            lambda msg: self._on_status("execute", msg), status_qos)
        self.create_subscription(
            GoalStatusArray, self.expand_status_topic,
            lambda msg: self._on_status("expand", msg), status_qos)
        self.create_subscription(
            Execute_FeedbackMessage, self.execute_feedback_topic,
            lambda msg: self._on_feedback("execute", msg), feedback_qos)
        self.create_subscription(
            Expand_FeedbackMessage, self.expand_feedback_topic,
            lambda msg: self._on_feedback("expand", msg), feedback_qos)
        self.create_subscription(Frame, self.can_rx_topic, self._on_can_rx, can_qos)
        self.create_subscription(Frame, self.can_tx_topic, self._on_can_tx, can_qos)

        self.parameter_client = AsyncParameterClient(self, controller_node_name)
        query_period = float(self.get_parameter("parameter_query_period_sec").value)
        if query_period <= 0.0:
            raise ValueError("parameter_query_period_sec must be greater than zero")
        self.parameter_timer = self.create_timer(query_period, self._query_controller_parameters)
        self.flush_timer = self.create_timer(0.25, self._flush_event_files)

        self._ensure_summary_header()
        self.get_logger().info(
            "Dice roller measurement started. Output: %s" % self.output_directory)
        self.get_logger().info(
            "Monitoring EXECUTE/EXPAND action status, feedback, and CAN RX/TX.")

    @staticmethod
    def _now():
        return time.time_ns(), time.monotonic_ns()

    @staticmethod
    def _time_text(system_ns):
        if system_ns is None:
            return ""
        return datetime.fromtimestamp(system_ns / 1_000_000_000).astimezone().isoformat(
            timespec="microseconds")

    @staticmethod
    def _elapsed_ms(later_ns, earlier_ns):
        if later_ns is None or earlier_ns is None:
            return ""
        return round((later_ns - earlier_ns) / 1_000_000.0, 3)

    @staticmethod
    def _uuid_text(raw_uuid):
        try:
            return str(uuid.UUID(bytes=bytes(raw_uuid)))
        except (ValueError, TypeError):
            return "-".join("%02x" % int(value) for value in raw_uuid)

    @staticmethod
    def _decode_float(frame):
        if frame.dlc < 4:
            return None
        try:
            value = struct.unpack("<f", bytes(frame.data[:4]))[0]
            return value if math.isfinite(value) else None
        except (struct.error, TypeError, ValueError):
            return None

    @staticmethod
    def _header_stamp_ns(frame):
        stamp = frame.header.stamp
        return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)

    def _ensure_summary_header(self):
        if self.summary_path.exists() and self.summary_path.stat().st_size > 0:
            with self.summary_path.open("r", newline="", encoding="utf-8") as stream:
                reader = csv.DictReader(stream)
                existing_fields = reader.fieldnames or []
                if existing_fields == SUMMARY_FIELDS:
                    return
                old_rows = list(reader)

            # Keep older measurement rows while adding columns introduced by
            # a newer recorder version. Replace atomically after the new file
            # has been fully written.
            temporary_path = self.summary_path.with_suffix(".csv.migrate.tmp")
            with temporary_path.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=SUMMARY_FIELDS)
                writer.writeheader()
                for old_row in old_rows:
                    writer.writerow({
                        field: old_row.get(field, "") for field in SUMMARY_FIELDS
                    })
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary_path, self.summary_path)
            self.get_logger().info("Updated summary.csv columns while preserving existing rows")
            return

        with self.summary_path.open("w", newline="", encoding="utf-8") as stream:
            csv.DictWriter(stream, fieldnames=SUMMARY_FIELDS).writeheader()

    def _create_session(self, action_type, goal_uuid, system_ns, steady_ns, source):
        stamp = datetime.fromtimestamp(system_ns / 1_000_000_000).astimezone().strftime(
            "%Y%m%d_%H%M%S_%f")
        filename = "%s_%s_%s.csv" % (action_type, stamp, goal_uuid.replace("-", "")[:8])
        path = self.events_directory / filename
        event_file = path.open("w", newline="", encoding="utf-8")
        writer = csv.DictWriter(
            event_file,
            fieldnames=[
                "event_index", "event", "system_time", "system_time_ns",
                "steady_time_ns", "elapsed_since_first_observation_ms",
                "action_type", "goal_uuid", "phase", "phase_name", "topic",
                "can_id", "can_data_hex", "header_stamp_ns",
                "decoded_value", "status", "detail",
            ],
        )
        writer.writeheader()
        session = ActionSession(
            action_type=action_type,
            goal_uuid=goal_uuid,
            event_path=path,
            event_file=event_file,
            event_writer=writer,
            first_observed_system_ns=system_ns,
            first_observed_steady_ns=steady_ns,
            start_basis=source,
            rotation_tolerance_snapshot=self.rotation_tolerance,
            lift_tolerance_snapshot=self.lift_tolerance,
            tolerance_source_snapshot=self.tolerance_source,
            rotation_motion_threshold_snapshot=self.rotation_motion_threshold,
            lift_motion_threshold_snapshot=self.lift_motion_threshold,
        )
        self.sessions[goal_uuid] = session
        self._mark(session, "first_observation", system_ns, steady_ns)
        self._event(session, "monitor_first_observation", system_ns, steady_ns,
                    detail="Session created from %s" % source)
        self.get_logger().info(
            "Monitoring %s action goal %s" % (action_type.upper(), goal_uuid))
        return session

    def _ensure_session(self, action_type, goal_uuid, system_ns, steady_ns, source):
        session = self.sessions.get(goal_uuid)
        if session is None:
            return self._create_session(action_type, goal_uuid, system_ns, steady_ns, source)
        return session

    def _event(
        self, session, event, system_ns, steady_ns, topic="", phase=None,
        phase_name="", can_id="", can_data_hex="", header_stamp_ns="",
        decoded_value="", status="", detail="",
    ):
        row = {
            "event_index": getattr(session, "_event_index", 0) + 1,
            "event": event,
            "system_time": self._time_text(system_ns),
            "system_time_ns": system_ns,
            "steady_time_ns": steady_ns,
            "elapsed_since_first_observation_ms": self._elapsed_ms(
                steady_ns, session.first_observed_steady_ns),
            "action_type": session.action_type,
            "goal_uuid": session.goal_uuid,
            "phase": "" if phase is None else phase,
            "phase_name": phase_name,
            "topic": topic,
            "can_id": can_id,
            "can_data_hex": can_data_hex,
            "header_stamp_ns": header_stamp_ns,
            "decoded_value": decoded_value,
            "status": status,
            "detail": detail,
        }
        session.event_writer.writerow(row)
        session._event_index = row["event_index"]
        # Avoid synchronous disk flushes on every high-rate CAN feedback frame.
        if row["event_index"] % 64 == 0:
            session.event_file.flush()

    def _flush_event_files(self):
        for session in list(self.sessions.values()):
            if not session.event_file.closed:
                session.event_file.flush()

    def _mark(self, session, name, system_ns, steady_ns):
        session.markers_system_ns.setdefault(name, system_ns)
        session.markers_steady_ns.setdefault(name, steady_ns)

    def _marker_time(self, session, name):
        return self._time_text(session.markers_system_ns.get(name))

    def _marker_elapsed_ms(self, session, later_name, earlier_name):
        return self._elapsed_ms(
            session.markers_steady_ns.get(later_name),
            session.markers_steady_ns.get(earlier_name))

    def _on_status(self, action_type, message):
        system_ns, steady_ns = self._now()
        for item in message.status_list:
            goal_uuid = self._uuid_text(item.goal_info.goal_id.uuid)
            status = int(item.status)
            if status in (
                GoalStatus.STATUS_ACCEPTED,
                GoalStatus.STATUS_EXECUTING,
                GoalStatus.STATUS_CANCELING,
            ):
                session = self._ensure_session(
                    action_type, goal_uuid, system_ns, steady_ns, "action_status")
                if status == GoalStatus.STATUS_ACCEPTED and session.accepted_steady_ns is None:
                    session.accepted_system_ns = system_ns
                    session.accepted_steady_ns = steady_ns
                    self._mark(session, "goal_accepted", system_ns, steady_ns)
                    self._event(session, "goal_accepted_observed", system_ns, steady_ns,
                                topic=self.execute_status_topic if action_type == "execute"
                                else self.expand_status_topic,
                                status=STATUS_NAMES[status])
                elif status == GoalStatus.STATUS_EXECUTING and session.executing_steady_ns is None:
                    session.executing_system_ns = system_ns
                    session.executing_steady_ns = steady_ns
                    self._mark(session, "goal_executing", system_ns, steady_ns)
                    self._event(session, "goal_executing_observed", system_ns, steady_ns,
                                status=STATUS_NAMES[status])
                if session.last_status != status:
                    if status == GoalStatus.STATUS_CANCELING:
                        self._event(session, "goal_canceling_observed", system_ns, steady_ns,
                                    status=STATUS_NAMES[status])
                    session.last_status = status
            elif status in (
                GoalStatus.STATUS_SUCCEEDED,
                GoalStatus.STATUS_CANCELED,
                GoalStatus.STATUS_ABORTED,
            ):
                session = self.sessions.get(goal_uuid)
                if session is not None:
                    session.terminal_status = STATUS_NAMES.get(status, str(status))
                    session.terminal_system_ns = system_ns
                    session.terminal_steady_ns = steady_ns
                    self._mark(session, "terminal", system_ns, steady_ns)
                    session.last_status = status
                    self._event(
                        session, "action_terminal_observed", system_ns, steady_ns,
                        topic=self.execute_status_topic if action_type == "execute"
                        else self.expand_status_topic,
                        status=session.terminal_status)
                    self._finalize_session(session)

    def _phase_name(self, action_type, phase):
        if action_type == "execute":
            return EXECUTE_PHASES.get(phase, "unknown_%d" % phase)
        return {0: "idle", 1: "expand_all"}.get(phase, "unknown_%d" % phase)

    def _reset_axis_stage(self, session, tx_id, rx_id):
        session.axis_stages[tx_id] = AxisStage(
            baseline=self.latest_feedback.get(rx_id))

    def _on_feedback(self, action_type, message):
        system_ns, steady_ns = self._now()
        goal_uuid = self._uuid_text(message.goal_id.uuid)
        session = self._ensure_session(
            action_type, goal_uuid, system_ns, steady_ns, "first_action_feedback")

        if session.first_feedback_steady_ns is None:
            session.first_feedback_system_ns = system_ns
            session.first_feedback_steady_ns = steady_ns
            self._mark(session, "first_feedback", system_ns, steady_ns)
            self._event(session, "first_action_feedback_observed", system_ns, steady_ns,
                        topic=self.execute_feedback_topic if action_type == "execute"
                        else self.expand_feedback_topic)

        feedback = message.feedback
        phase = int(feedback.phase)
        detail = str(feedback.detail)
        if session.last_phase != phase:
            phase_name = self._phase_name(action_type, phase)
            session.phase_first_steady_ns.setdefault(phase, steady_ns)
            session.phase_history.append((phase, phase_name, system_ns, steady_ns))
            self._event(
                session, "phase_changed", system_ns, steady_ns,
                topic=self.execute_feedback_topic if action_type == "execute"
                else self.expand_feedback_topic,
                phase=phase, phase_name=phase_name,
                detail="progress=%.4f; %s" % (float(feedback.progress), detail))
            session.last_phase = phase

            if action_type == "expand" and phase == 1:
                # EXPANDの最初のCAN送信は最初のfeedbackより先に届く場合がある。
                # 既に取得済みの最初の目標値・基準値は保持する。
                if 0x1A0 not in session.axis_stages:
                    self._reset_axis_stage(session, 0x1A0, 0x2A0)
                if 0x1A1 not in session.axis_stages:
                    self._reset_axis_stage(session, 0x1A1, 0x2A1)
            elif action_type == "execute":
                if phase in (3, 5, 11, 12):
                    self._reset_axis_stage(session, 0x1A1, 0x2A1)
                elif phase == 4:
                    self._reset_axis_stage(session, 0x1A0, 0x2A0)
                    if phase == 4:
                        self._mark(session, "rotation_phase", system_ns, steady_ns)

    def _on_can_tx(self, frame):
        if frame is None or frame.is_error or frame.is_rtr or frame.is_extended:
            return
        can_id = int(frame.id)
        if can_id not in (0x1A0, 0x1A1, 0x1A2):
            return
        system_ns, steady_ns = self._now()
        raw = bytes(frame.data[:frame.dlc])
        value = self._decode_float(frame) if can_id in (0x1A0, 0x1A1) else (
            int(raw[0]) if raw else None)
        for session in list(self.sessions.values()):
            session.first_can_tx_steady_ns.setdefault(can_id, steady_ns)
            self._event(
                session, "can_tx", system_ns, steady_ns,
                topic=self.can_tx_topic, can_id="0x%03X" % can_id,
                can_data_hex=raw.hex(), header_stamp_ns=self._header_stamp_ns(frame),
                decoded_value="" if value is None else value)

            if can_id in (0x1A0, 0x1A1) and value is not None:
                rx_id = 0x2A0 if can_id == 0x1A0 else 0x2A1
                stage = session.axis_stages.setdefault(
                    can_id, AxisStage(baseline=self.latest_feedback.get(rx_id)))
                is_new_target = stage.target is None or abs(float(value) - stage.target) > 1e-6
                if is_new_target:
                    stage.target = float(value)
                    stage.baseline = self.latest_feedback.get(rx_id)
                    stage.target_tx_ns = steady_ns
                    stage.motion_ns = None
                    stage.reached_ns = None
                    marker_prefix = "rotation" if can_id == 0x1A0 else "lift"
                    self._mark(session, marker_prefix + "_target_tx", system_ns, steady_ns)
                    self._event(
                        session, "axis_target_command", system_ns, steady_ns,
                        topic=self.can_tx_topic, can_id="0x%03X" % can_id,
                        can_data_hex=raw.hex(), header_stamp_ns=self._header_stamp_ns(frame),
                        decoded_value=float(value),
                        detail="baseline=%s" % stage.baseline)
            elif can_id == 0x1A2 and value is not None:
                expected_state = 0 if int(value) == 0 else 1
                if expected_state != session.gripper_expected_state:
                    session.gripper_expected_state = expected_state
                if expected_state == 1 and session.first_gripper_close_tx_ns is None:
                    session.first_gripper_close_tx_ns = steady_ns
                    self._mark(session, "gripper_close_tx", system_ns, steady_ns)

    def _on_can_rx(self, frame):
        if frame is None or frame.is_error or frame.is_rtr or frame.is_extended:
            return
        can_id = int(frame.id)
        if can_id not in (0x2A0, 0x2A1, 0x2A2):
            return
        system_ns, steady_ns = self._now()
        raw = bytes(frame.data[:frame.dlc])
        if can_id in (0x2A0, 0x2A1):
            value = self._decode_float(frame)
            if value is None:
                return
        else:
            if not raw:
                return
            value = int(raw[0])
        self.latest_feedback[can_id] = float(value)

        for session in list(self.sessions.values()):
            self._event(
                session, "can_rx", system_ns, steady_ns,
                topic=self.can_rx_topic, can_id="0x%03X" % can_id,
                can_data_hex=raw.hex(), header_stamp_ns=self._header_stamp_ns(frame),
                decoded_value=value)

            if can_id in (0x2A0, 0x2A1):
                tx_id = 0x1A0 if can_id == 0x2A0 else 0x1A1
                stage = session.axis_stages.get(tx_id)
                if stage is None or stage.target is None:
                    continue
                if stage.baseline is None:
                    stage.baseline = float(value)
                    self._event(
                        session, "axis_motion_baseline_captured", system_ns, steady_ns,
                        topic=self.can_rx_topic, can_id="0x%03X" % can_id,
                        can_data_hex=raw.hex(), header_stamp_ns=self._header_stamp_ns(frame),
                        decoded_value=value,
                        detail="First feedback sample after target command")
                threshold = (self.rotation_motion_threshold if can_id == 0x2A0
                             else self.lift_motion_threshold)
                tolerance = self.rotation_tolerance if can_id == 0x2A0 else self.lift_tolerance
                axis = "rotation" if can_id == 0x2A0 else "lift"

                if (stage.motion_ns is None and stage.baseline is not None and
                        abs(float(value) - stage.baseline) >= threshold):
                    stage.motion_ns = steady_ns
                    self._mark(session, axis + "_motion", system_ns, steady_ns)
                    self._event(
                        session, "axis_motion_started", system_ns, steady_ns,
                        topic=self.can_rx_topic, can_id="0x%03X" % can_id,
                        can_data_hex=raw.hex(), header_stamp_ns=self._header_stamp_ns(frame),
                        decoded_value=value,
                        detail="%s; baseline=%s; threshold=%s" %
                        (axis, stage.baseline, threshold))

                if (stage.reached_ns is None and
                        abs(float(value) - stage.target) <= tolerance):
                    stage.reached_ns = steady_ns
                    self._mark(session, axis + "_reached", system_ns, steady_ns)
                    self._event(
                        session, "axis_target_entered_tolerance", system_ns, steady_ns,
                        topic=self.can_rx_topic, can_id="0x%03X" % can_id,
                        can_data_hex=raw.hex(), header_stamp_ns=self._header_stamp_ns(frame),
                        decoded_value=value,
                        detail="%s; target=%s; tolerance=%s" %
                        (axis, stage.target, tolerance))

            elif can_id == 0x2A2:
                if int(value) == 1 and session.gripper_expected_state == 1:
                    if session.gripper_closed_feedback_ns is None:
                        session.gripper_closed_feedback_ns = steady_ns
                        self._mark(session, "gripper_closed", system_ns, steady_ns)
                        self._event(
                            session, "gripper_closed_feedback_confirmed", system_ns, steady_ns,
                            topic=self.can_rx_topic, can_id="0x2A2",
                            can_data_hex=raw.hex(), header_stamp_ns=self._header_stamp_ns(frame),
                            decoded_value=value)

    def _query_controller_parameters(self):
        if self.parameter_values_loaded or self.parameter_request_pending:
            return
        if not self.parameter_client.services_are_ready():
            return
        self.parameter_request_pending = True
        future = self.parameter_client.get_parameters([
            "rotation_tolerance_deg",
            "lift_position_tolerance_mm",
        ])
        future.add_done_callback(self._on_controller_parameters)

    def _on_controller_parameters(self, future):
        self.parameter_request_pending = False
        try:
            response = future.result()
            values = response.values
            if len(values) != 2:
                raise RuntimeError("Controller returned an unexpected parameter count")
            rotation_tolerance = float(values[0].double_value)
            lift_tolerance = float(values[1].double_value)
            if (not math.isfinite(rotation_tolerance) or rotation_tolerance < 0.0 or
                    not math.isfinite(lift_tolerance) or lift_tolerance < 0.0):
                raise ValueError("Controller tolerances are invalid")
            self.rotation_tolerance = rotation_tolerance
            self.lift_tolerance = lift_tolerance
            self.parameter_values_loaded = True
            self.tolerance_source = "dice_roller_node"
            self.get_logger().info(
                "Using live dice_roller tolerances: rotation=%.3f deg, lift=%.3f mm" %
                (self.rotation_tolerance, self.lift_tolerance))
        except Exception as error:
            self.get_logger().warning(
                "Could not read dice_roller tolerances; using measurement.yaml fallback: %s" %
                error)

    def _phase_duration_ms(self, session, phase):
        for index, item in enumerate(session.phase_history):
            if item[0] != phase:
                continue
            start_ns = item[3]
            if index + 1 < len(session.phase_history):
                end_ns = session.phase_history[index + 1][3]
            else:
                end_ns = session.terminal_steady_ns
            return self._elapsed_ms(end_ns, start_ns)
        return ""

    def _summary_row(self, session):
        first = session.first_observed_steady_ns
        accepted = session.markers_steady_ns.get("goal_accepted")
        terminal = session.markers_steady_ns.get("terminal")

        return {
            "action_type": session.action_type,
            "goal_uuid": session.goal_uuid,
            "terminal_status": session.terminal_status,
            "start_basis": session.start_basis,
            "first_observed_at": self._marker_time(session, "first_observation"),
            "goal_accepted_observed_at": self._marker_time(session, "goal_accepted"),
            "first_feedback_observed_at": self._marker_time(session, "first_feedback"),
            "terminal_observed_at": self._marker_time(session, "terminal"),
            "action_total_from_first_observation_ms": self._elapsed_ms(terminal, first),
            "action_total_from_goal_accepted_observation_ms": self._elapsed_ms(
                terminal, accepted),
            "accepted_to_first_feedback_ms": self._marker_elapsed_ms(
                session, "first_feedback", "goal_accepted"),
            "first_gripper_close_tx_at": self._marker_time(session, "gripper_close_tx"),
            "gripper_closed_feedback_at": self._marker_time(session, "gripper_closed"),
            "first_lift_target_tx_at": self._marker_time(session, "lift_target_tx"),
            "first_lift_motion_at": self._marker_time(session, "lift_motion"),
            "first_lift_target_in_tolerance_at": self._marker_time(session, "lift_reached"),
            "rotation_phase_observed_at": self._marker_time(session, "rotation_phase"),
            "first_rotation_target_tx_at": self._marker_time(session, "rotation_target_tx"),
            "first_rotation_motion_at": self._marker_time(session, "rotation_motion"),
            "first_rotation_target_in_tolerance_at": self._marker_time(session, "rotation_reached"),
            "lift_target_to_motion_ms": self._marker_elapsed_ms(
                session, "lift_motion", "lift_target_tx"),
            "lift_target_to_reached_ms": self._marker_elapsed_ms(
                session, "lift_reached", "lift_target_tx"),
            "lift_reached_to_rotation_phase_ms": self._marker_elapsed_ms(
                session, "rotation_phase", "lift_reached"),
            "rotation_phase_to_can_tx_ms": self._marker_elapsed_ms(
                session, "rotation_target_tx", "rotation_phase"),
            "rotation_can_tx_to_motion_ms": self._marker_elapsed_ms(
                session, "rotation_motion", "rotation_target_tx"),
            "rotation_motion_to_reached_ms": self._marker_elapsed_ms(
                session, "rotation_reached", "rotation_motion"),
            "rotation_tolerance_deg": session.rotation_tolerance_snapshot,
            "lift_position_tolerance_mm": session.lift_tolerance_snapshot,
            "tolerance_source": session.tolerance_source_snapshot,
            "rotation_motion_threshold_deg": session.rotation_motion_threshold_snapshot,
            "lift_motion_threshold_mm": session.lift_motion_threshold_snapshot,
            "phase_1_expand_ms": self._phase_duration_ms(session, 1),
            "phase_2_close_gripper_ms": self._phase_duration_ms(session, 2),
            "phase_3_lift_ms": self._phase_duration_ms(session, 3),
            "phase_4_rotate_ms": self._phase_duration_ms(session, 4),
            "phase_5_front_lift_ms": self._phase_duration_ms(session, 5),
            "phase_6_front_open_gripper_ms": self._phase_duration_ms(session, 6),
            "phase_7_back_start_service_ms": self._phase_duration_ms(session, 7),
            "phase_8_back_open_gripper_ms": self._phase_duration_ms(session, 8),
            "phase_9_back_end_service_ms": self._phase_duration_ms(session, 9),
            "phase_10_cleanup_end_service_ms": self._phase_duration_ms(session, 10),
            "phase_11_back_lift_ms": self._phase_duration_ms(session, 11),
            "phase_12_none_lift_0_ms": self._phase_duration_ms(session, 12),
            "phase_13_none_open_gripper_ms": self._phase_duration_ms(session, 13),
            "phase_14_gripper_close_wait_ms": self._phase_duration_ms(session, 14),
            "events_file": str(session.event_path),
        }

    def _finalize_session(self, session, forced_status=None):
        if forced_status:
            session.terminal_status = forced_status
            system_ns, steady_ns = self._now()
            session.terminal_system_ns = system_ns
            session.terminal_steady_ns = steady_ns
            self._mark(session, "terminal", system_ns, steady_ns)
            self._event(session, "monitor_stopped", system_ns, steady_ns,
                        status=forced_status)

        row = self._summary_row(session)
        with self.summary_path.open("a", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=SUMMARY_FIELDS)
            writer.writerow(row)
            stream.flush()
            os.fsync(stream.fileno())

        session.event_file.flush()
        session.event_file.close()
        self.sessions.pop(session.goal_uuid, None)
        self.get_logger().info(
            "Recorded %s action %s: %s; total=%s ms" % (
                session.action_type.upper(), session.goal_uuid,
                session.terminal_status,
                row["action_total_from_goal_accepted_observation_ms"] or
                row["action_total_from_first_observation_ms"]))

    def close_active_sessions(self):
        for session in list(self.sessions.values()):
            self._finalize_session(session, forced_status="MONITOR_STOPPED")


def main(args=None):
    rclpy.init(args=args)
    node = DiceRollerMeasurementNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_active_sessions()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
