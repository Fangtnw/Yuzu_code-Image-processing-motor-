"""Operator GUI for guarded manual control and peeling-sequence operation."""

import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time
import uuid
import tkinter as tk
from tkinter import messagebox, ttk

import rclpy
from control_msgs.msg import DynamicJointState
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float32, Float32MultiArray, Float64, Float64MultiArray, String

from motor_controller.conveyor_index import NOMINAL_PITCH_MM, TRANSMISSION_RATIO, TRAVEL_CALIBRATION, OPERATING_MAX_RPM, OPERATING_SPEED_MM_S
from motor_controller.motor5_gui_steps import stepped_motor5_target
from motor_controller.yuzu_contour_feed import ContourFeedProfile
from motor_controller.yuzu_contour_feed_preview import build_rows
from motor_controller.yuzu_motor1_reference import Motor1CameraReference
from motor_controller.peeling_contour_plan import MAX_SWEEP_SPEED_DEG_S, build_step3_actions


MOTOR1_TOPIC = "/yuzu/motor1/target_position_mm"
MOTOR2_TOPIC = "/yuzu/motor2/target_velocity_rpm"
MOTOR2_PROFILE_TOPIC = "/motor2_velocity_controller/commands_rpm"
MOTOR3_TOPIC = "/yuzu/motor3/target_position_mm"
MOTOR4_TOPIC = "/yuzu/motor4/target_position_mm"
MOTOR5_TOPIC = "/yuzu/motor5/target_position_deg"
MOTOR5_SET_ZERO_TOPIC = "/yuzu/motor5/set_zero"
MOTOR5_MANUAL_STEP_TOPIC = "/yuzu/motor5/jog_deg"
MOTOR5_ZERO_POSITION_TOPIC = "/yuzu/motor5/zero_position_rad"
MOTOR6_TOPIC = "/yuzu/motor6/stop"
MOTOR6_PROFILE_TOPIC = "/motor6_conveyor/commands_rpm"
MOTOR6_INDEX_TOPIC = "/yuzu/motor6/index_request"
MOTOR6_STATUS_TOPIC = "/yuzu/motor6/index_status"
MOTOR7_TOPIC = "/yuzu/motor7/target_position_mm"
MOTOR7_ZERO_TOPIC = "/yuzu/motor7/zero_position_m"
MOTOR7_MAX_POSITION_MM = 400.0
MOTOR7_DEFAULT_SPEED_MM_S = 450.0
MOTOR7_MAX_SPEED_MM_S = 600.0
MOTOR7_DEFAULT_MOTOR1_CLEARANCE_MM = 150.0
MOTOR7_TRANSFER_READY = True  # Sequence endpoints are required operator inputs.
AXIS1_MIN_MM = 0.0
AXIS1_MAX_MM = 400.0
AXIS1_DEFAULT_MAX_MM = 250.0
AXIS1_INCREMENT_MM = 0.0012
AXIS1_PARK_MM = 0.0
AXIS1_VELOCITY_MM_S = 450.0
AXIS1_ACCELERATION_MM_S2 = 225.0  # reaches 450 mm/s in 2 s on a long move
AXIS2_GUI_MAX_RPM = 416.0  # 100% of the published Motor 2 output maximum
AXIS2_ACCELERATION_RPM_S = 832.0  # reaches 416 rpm in 0.5 s
MOTOR4_MIN_MM = 0.0
MOTOR4_MAX_MM = 30.0
MOTOR4_INCREMENT_MM = 0.0001
MOTOR3_MIN_MM = 0.0
MOTOR3_MAX_MM = 30.0
MOTOR3_INCREMENT_MM = 0.0001
MOTOR3_4_VELOCITY_MM_S = 40.0
MOTOR3_4_MIN_VELOCITY_MM_S = 0.1
MOTOR3_ACCELERATION_MM_S2 = 200.0  # reaches 40 mm/s in 0.2 s
MOTOR4_ACCELERATION_MM_S2 = 200.0
MOTOR5_HARD_ANGLE_DEG = 180.0
MOTOR5_MAX_ANGLE_DEG = 45.0
MOTOR5_DEFAULT_MIN_ANGLE_DEG = -180.0
MOTOR5_HARDWARE_STEP_DEG = 0.0018
MOTOR5_VELOCITY_RPM = 150.0
MOTOR5_MANUAL_DEFAULT_RPM = 20.0
MOTOR5_ACCELERATION_RPM_S = 300.0  # reaches 150 rpm in 0.5 s
MOTOR6_GUI_MAX_RPM = OPERATING_MAX_RPM
MOTOR6_ACCELERATION_RPM_S = 120.0  # reaches 60 rpm in 0.5 s
MOTOR6_PULLEY_DIAMETER_MM = 30.0
MOTOR6_GUI_MAX_MM_S = OPERATING_SPEED_MM_S
MOTOR6_DEFAULT_INDEX_SPEED_MM_S = 100.0
FEEDBACK_STALE_S = 2.0
OPERATION_ENABLED_MASK = 0x006F
OPERATION_ENABLED_VALUE = 0x0027


def aligned_axis1_position_m(requested_mm: float, maximum_mm: float = AXIS1_DEFAULT_MAX_MM) -> float:
    """Validate and align an operator position to one Axis 1 encoder count."""
    if not math.isfinite(requested_mm):
        raise ValueError("Motor 1 position must be a finite number")
    if not math.isfinite(maximum_mm) or not 0.0 < maximum_mm <= AXIS1_MAX_MM:
        raise ValueError("Motor 1 maximum must be within 0..400 mm")
    if not AXIS1_MIN_MM <= requested_mm <= maximum_mm:
        raise ValueError(
            f"Motor 1 position must be at least {AXIS1_MIN_MM:.3f} mm and no more than {maximum_mm:.1f} mm"
        )
    counts = round(requested_mm / AXIS1_INCREMENT_MM)
    aligned_mm = counts * AXIS1_INCREMENT_MM
    if not AXIS1_MIN_MM <= aligned_mm <= maximum_mm:
        raise ValueError("Aligned Motor 1 position is outside the guarded range")
    return aligned_mm / 1000.0


def checked_axis2_rpm(requested_rpm: float) -> float:
    """Validate an operator RPM against the GUI commissioning ceiling."""
    if not math.isfinite(requested_rpm):
        raise ValueError("Motor 2 speed must be a finite number")
    if not 0.0 <= requested_rpm <= AXIS2_GUI_MAX_RPM:
        raise ValueError(f"Motor 2 speed must be 0..{AXIS2_GUI_MAX_RPM:.1f} rpm")
    return requested_rpm


def checked_rotary_ramp(
    acceleration: float,
    deceleration: float,
    maximum: float,
    requested_rpm: float,
) -> tuple[float, float]:
    if not all(math.isfinite(value) and 0.0 < value <= maximum for value in (acceleration, deceleration)):
        raise ValueError(f"Acceleration and deceleration must be within 0..{maximum:.1f} rpm/s")
    minimum = abs(requested_rpm) / 0.5
    if acceleration + 1e-9 < minimum or deceleration + 1e-9 < minimum:
        raise ValueError(
            f"At {abs(requested_rpm):.1f} rpm, acceleration and deceleration must be at least "
            f"{minimum:.1f} rpm/s to meet the 0.5 s ramp requirement"
        )
    return acceleration, deceleration


def aligned_motor4_position_mm(requested_mm: float) -> float:
    """Validate and align Motor 4 to its 0.0001 mm hardware count."""
    if not math.isfinite(requested_mm):
        raise ValueError("Motor 4 position must be a finite number")
    if not MOTOR4_MIN_MM <= requested_mm <= MOTOR4_MAX_MM:
        raise ValueError(f"Motor 4 position must be 0..{MOTOR4_MAX_MM:g} mm")
    aligned_mm = round(requested_mm / MOTOR4_INCREMENT_MM) * MOTOR4_INCREMENT_MM
    if not MOTOR4_MIN_MM <= aligned_mm <= MOTOR4_MAX_MM:
        raise ValueError("Aligned Motor 4 position is outside the guarded range")
    return aligned_mm


def aligned_motor3_position_mm(requested_mm: float) -> float:
    """Validate and align Motor 3 to its 0.0001 mm hardware count."""
    if not math.isfinite(requested_mm):
        raise ValueError("Motor 3 position must be a finite number")
    if not MOTOR3_MIN_MM <= requested_mm <= MOTOR3_MAX_MM:
        raise ValueError(f"Motor 3 position must be 0..{MOTOR3_MAX_MM:g} mm")
    aligned_mm = round(requested_mm / MOTOR3_INCREMENT_MM) * MOTOR3_INCREMENT_MM
    if not MOTOR3_MIN_MM <= aligned_mm <= MOTOR3_MAX_MM:
        raise ValueError("Aligned Motor 3 position is outside the guarded range")
    return aligned_mm


def checked_motor6_speed_mm_s(requested_mm_s: float) -> float:
    """Validate belt speed and convert it to gearbox-output RPM."""
    if not math.isfinite(requested_mm_s):
        raise ValueError("Motor 6 belt speed must be a finite number")
    if not 0.0 <= requested_mm_s <= MOTOR6_GUI_MAX_MM_S + 0.0005:
        raise ValueError(
            f"Motor 6 belt speed must be 0..{MOTOR6_GUI_MAX_MM_S:.2f} mm/s"
        )
    return min(requested_mm_s, MOTOR6_GUI_MAX_MM_S) * 60.0 / (math.pi * MOTOR6_PULLEY_DIAMETER_MM * TRANSMISSION_RATIO * TRAVEL_CALIBRATION)


class YuzuOperatorNode(Node):
    def __init__(self) -> None:
        super().__init__("yuzu_peeler_gui")
        self.motor1_publisher = self.create_publisher(Float64, MOTOR1_TOPIC, 10)
        self.motor1_max_limit_publisher = self.create_publisher(
            Float64, "/yuzu/motor1/set_max_position_mm", 10)
        self.motor1_speed_publisher = self.create_publisher(
            Float64, "/yuzu/motor1/set_max_velocity_mm_s", 10)
        self.motor2_publisher = self.create_publisher(Float64, MOTOR2_TOPIC, 10)
        self.motor2_profile_publisher = self.create_publisher(Float64MultiArray, MOTOR2_PROFILE_TOPIC, 10)
        self.motor3_publisher = self.create_publisher(Float64, MOTOR3_TOPIC, 10)
        self.motor4_publisher = self.create_publisher(Float64, MOTOR4_TOPIC, 10)
        self.motor3_speed_publisher = self.create_publisher(Float64, "/yuzu/motor3/max_velocity_mm_s", 10)
        self.motor4_speed_publisher = self.create_publisher(Float64, "/yuzu/motor4/max_velocity_mm_s", 10)
        self.motor5_publisher = self.create_publisher(Float64, MOTOR5_TOPIC, 10)
        self.motor5_speed_publisher = self.create_publisher(
            Float64, "/yuzu/motor5/max_velocity_deg_s", 10)
        self.motor5_min_limit_publisher = self.create_publisher(
            Float64, "/yuzu/motor5/set_min_angle_deg", 10)
        self.motor5_zero_publisher = self.create_publisher(Empty, MOTOR5_SET_ZERO_TOPIC, 10)
        self.motor5_manual_step_publisher = self.create_publisher(Float64, MOTOR5_MANUAL_STEP_TOPIC, 10)
        self.motor6_publisher = self.create_publisher(Empty, MOTOR6_TOPIC, 10)
        self.motor6_profile_publisher = self.create_publisher(Float64MultiArray, MOTOR6_PROFILE_TOPIC, 10)
        self.motor6_index_publisher = self.create_publisher(String, MOTOR6_INDEX_TOPIC, 1)
        self.motor7_publisher = self.create_publisher(Float64, MOTOR7_TOPIC, 10)
        self.motor7_limit_publisher = self.create_publisher(Float64, "/yuzu/motor7/set_max_travel_mm", 10)
        self.motor7_speed_publisher = self.create_publisher(Float64, "/yuzu/motor7/set_max_velocity_mm_s", 10)
        self.motor7_clearance_publisher = self.create_publisher(Float64, "/yuzu/motor7/set_motor1_clearance_max_mm", 10)
        self.motor6_index_status = {}
        self.motor6_index_status_time = None
        self.create_subscription(String, MOTOR6_STATUS_TOPIC, self._motor6_index_status, 1)
        zero_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Float64, "/yuzu/motor1/max_position_mm", self._motor1_max_limit, zero_qos)
        self.create_subscription(Float64, "/yuzu/motor1/max_velocity_mm_s", self._motor1_speed, zero_qos)
        self.create_subscription(Float64, "/yuzu/motor5/min_angle_deg", self._motor5_min_limit, zero_qos)
        self.create_subscription(Float64, MOTOR5_ZERO_POSITION_TOPIC, self._motor5_zero_position, zero_qos)
        self.create_subscription(Float64, MOTOR7_ZERO_TOPIC, self._motor7_zero_position, zero_qos)
        self.create_subscription(Float64, "/yuzu/motor7/max_travel_mm", self._motor7_limit, zero_qos)
        self.create_subscription(Float64, "/yuzu/motor7/max_velocity_mm_s", self._motor7_speed, zero_qos)
        self.create_subscription(Float64, "/yuzu/motor7/motor1_clearance_max_mm", self._motor7_clearance, zero_qos)
        self.create_subscription(JointState, "/joint_states", self._joint_state, 1)
        self.create_subscription(Float32, "/yuzu/y_offset_mm", self._camera_offset, 1)
        self.create_subscription(Float32MultiArray, "/yuzu/contour_point_offsets", self._camera_contour, 1)
        self.create_subscription(
            DynamicJointState, "/dynamic_joint_states", self._dynamic_joint_state, 1
        )
        self.axis1_position_m = None
        self.motor1_max_limit_mm = None
        self.motor1_speed_mm_s = None
        self.motor5_min_limit_deg = None
        self.axis2_velocity_rad_s = None
        self.motor3_position_m = None
        self.motor4_position_m = None
        self.motor5_position_rad = None
        self.motor5_zero_position_rad = None
        self.motor6_position_rad = None
        self.motor6_velocity_rad_s = None
        self.motor7_position_m = None
        self.motor7_zero_position_m = None
        self.motor7_max_travel_mm = None
        self.motor7_speed_mm_s = None
        self.motor7_clearance_max_mm = None
        self.drive_status = {f"motor{motor}": None for motor in range(1, 8)}
        self.feedback_times = {
            "motor1": None,
            "motor2": None,
            "motor3": None,
            "motor4": None,
            "motor5": None,
            "motor6": None,
            "motor7": None,
        }
        self.camera_offset = None
        self.camera_offset_at = 0.0
        self.camera_contour = None
        self.camera_contour_at = 0.0

    def _motor1_max_limit(self, message: Float64) -> None:
        if math.isfinite(message.data) and 0.0 < message.data <= AXIS1_MAX_MM:
            self.motor1_max_limit_mm = message.data

    def _motor1_speed(self, message: Float64) -> None:
        if math.isfinite(message.data) and 0.0 < message.data <= 600.0:
            self.motor1_speed_mm_s = message.data

    def _motor5_min_limit(self, message: Float64) -> None:
        if math.isfinite(message.data) and -MOTOR5_HARD_ANGLE_DEG <= message.data <= 0.0:
            self.motor5_min_limit_deg = message.data

    def publish_motor1_max_limit(self, maximum_mm: float) -> None:
        self.motor1_max_limit_publisher.publish(Float64(data=maximum_mm))

    def publish_motor1_speed(self, speed_mm_s: float) -> None:
        self.motor1_speed_publisher.publish(Float64(data=speed_mm_s))

    def publish_motor5_min_limit(self, minimum_deg: float) -> None:
        self.motor5_min_limit_publisher.publish(Float64(data=minimum_deg))

    def _camera_offset(self, message: Float32) -> None:
        if math.isfinite(message.data):
            self.camera_offset = float(message.data)
            self.camera_offset_at = time.monotonic()

    def _camera_contour(self, message: Float32MultiArray) -> None:
        try:
            ContourFeedProfile(message.data)
        except ValueError:
            return
        self.camera_contour = tuple(message.data)
        self.camera_contour_at = time.monotonic()

    def _motor6_index_status(self, message: String) -> None:
        try:
            status = json.loads(message.data)
            if not isinstance(status, dict) or not all(
                key in status for key in ("session", "state", "reference_id", "index", "stopped", "fresh", "pitch_mm")
            ):
                return
        except (ValueError, TypeError):
            return
        self.motor6_index_status = status
        self.motor6_index_status_time = time.monotonic()

    def _motor5_zero_position(self, message: Float64) -> None:
        if math.isfinite(message.data):
            self.motor5_zero_position_rad = message.data

    def _motor7_zero_position(self, message: Float64) -> None:
        if math.isfinite(message.data):
            self.motor7_zero_position_m = message.data

    def _motor7_limit(self, message: Float64) -> None:
        if math.isfinite(message.data) and 0.0 < message.data <= MOTOR7_MAX_POSITION_MM:
            self.motor7_max_travel_mm = message.data

    def _motor7_speed(self, message: Float64) -> None:
        if math.isfinite(message.data) and 0.1 <= message.data <= MOTOR7_MAX_SPEED_MM_S:
            self.motor7_speed_mm_s = message.data

    def _motor7_clearance(self, message: Float64) -> None:
        if math.isfinite(message.data) and 0.0 <= message.data <= AXIS1_MAX_MM:
            self.motor7_clearance_max_mm = message.data

    def motor6_status_fresh(self) -> bool:
        return (self.motor6_index_status_time is not None
                and time.monotonic() - self.motor6_index_status_time <= 0.35)

    def publish_motor6_index(self, request: dict) -> None:
        self.motor6_index_publisher.publish(String(data=json.dumps(request, allow_nan=False)))

    def _mark_feedback(self, motor: str) -> None:
        self.feedback_times[motor] = self.get_clock().now()

    def _joint_state(self, message: JointState) -> None:
        if "motor1_motor2" in message.name:
            index = message.name.index("motor1_motor2")
            if index < len(message.position) and math.isfinite(message.position[index]):
                self.axis1_position_m = message.position[index]
                self._mark_feedback("motor1")
            if index < len(message.velocity) and math.isfinite(message.velocity[index]):
                self.axis2_velocity_rad_s = message.velocity[index]
                self._mark_feedback("motor2")
        if "axis1_joint" in message.name:
            index = message.name.index("axis1_joint")
            if index < len(message.position) and math.isfinite(message.position[index]):
                self.axis1_position_m = message.position[index]
                self._mark_feedback("motor1")
        if "axis2_joint" in message.name:
            index = message.name.index("axis2_joint")
            if index < len(message.velocity) and math.isfinite(message.velocity[index]):
                self.axis2_velocity_rad_s = message.velocity[index]
                self._mark_feedback("motor2")
        if "motor4_joint" in message.name:
            index = message.name.index("motor4_joint")
            if index < len(message.position) and math.isfinite(message.position[index]):
                self.motor4_position_m = message.position[index]
                self._mark_feedback("motor4")
        if "motor6_joint" in message.name:
            index = message.name.index("motor6_joint")
            if index < len(message.position) and math.isfinite(message.position[index]):
                self.motor6_position_rad = message.position[index]
                self._mark_feedback("motor6")
            if index < len(message.velocity) and math.isfinite(message.velocity[index]):
                self.motor6_velocity_rad_s = message.velocity[index]
                self._mark_feedback("motor6")
        if "motor7_joint" in message.name:
            index = message.name.index("motor7_joint")
            if index < len(message.position) and math.isfinite(message.position[index]):
                self.motor7_position_m = message.position[index]
                self._mark_feedback("motor7")

    def _dynamic_joint_state(self, message: DynamicJointState) -> None:
        channels = (
            ("motor7_joint", "motor3_position", "motor3_position_m", "motor3"),
            ("motor7_joint", "motor5_position", "motor5_position_rad", "motor5"),
            ("motor1_motor2", "motor6_velocity", "motor6_velocity_rad_s", "motor6"),
            ("motor1_motor2", "motor6_position", "motor6_position_rad", "motor6"),
            ("motor1_motor2", "motor1_status", "drive_status[1]", "status1"),
            ("motor1_motor2", "motor2_status", "drive_status[2]", "status2"),
            ("motor7_joint", "motor3_status", "drive_status[3]", "status3"),
            ("motor4_joint", "motor4_status", "drive_status[4]", "status4"),
            ("motor7_joint", "motor5_status", "drive_status[5]", "status5"),
            ("motor1_motor2", "motor6_status", "drive_status[6]", "status6"),
            ("motor7_joint", "motor7_status", "drive_status[7]", "status7"),
        )
        for joint_name, interface_name, attribute, motor in channels:
            try:
                joint_index = message.joint_names.index(joint_name)
                interfaces = message.interface_values[joint_index]
                interface_index = interfaces.interface_names.index(interface_name)
                position = interfaces.values[interface_index]
            except (ValueError, IndexError):
                continue
            if math.isfinite(position):
                if attribute.startswith("drive_status["):
                    index = int(attribute[-2])
                    self.drive_status[f"motor{index}"] = int(position)
                    self._mark_feedback(f"motor{index}")
                else:
                    setattr(self, attribute, position)
                    self._mark_feedback(motor)

    def publish_axis1(self, position_m: float) -> None:
        message = Float64()
        message.data = position_m * 1000.0
        self.motor1_publisher.publish(message)

    def publish_axis2(self, rpm: float) -> None:
        message = Float64()
        message.data = rpm
        self.motor2_publisher.publish(message)

    def publish_axis2_profile(self, rpm: float, acceleration: float, deceleration: float) -> None:
        message = Float64MultiArray()
        message.data = [rpm, acceleration, deceleration]
        self.motor2_profile_publisher.publish(message)

    def publish_motor3(self, position_mm: float) -> None:
        message = Float64()
        message.data = position_mm
        self.motor3_publisher.publish(message)

    def publish_motor4(self, position_mm: float) -> None:
        message = Float64()
        message.data = position_mm
        self.motor4_publisher.publish(message)

    def publish_motor7(self, relative_mm: float) -> None:
        self.motor7_publisher.publish(Float64(data=relative_mm))

    def publish_motor7_limit(self, maximum_mm: float) -> None:
        self.motor7_limit_publisher.publish(Float64(data=maximum_mm))

    def publish_motor7_speed(self, speed_mm_s: float) -> None:
        self.motor7_speed_publisher.publish(Float64(data=speed_mm_s))

    def publish_motor7_clearance(self, maximum_mm: float) -> None:
        self.motor7_clearance_publisher.publish(Float64(data=maximum_mm))

    def publish_slide_speed(self, motor: int, speed_mm_s: float) -> None:
        publisher = {3: self.motor3_speed_publisher, 4: self.motor4_speed_publisher}[motor]
        publisher.publish(Float64(data=speed_mm_s))

    def publish_motor5(self, angle_deg: float) -> None:
        message = Float64()
        message.data = angle_deg
        self.motor5_publisher.publish(message)

    def publish_motor5_speed(self, rpm: float) -> None:
        self.motor5_speed_publisher.publish(Float64(data=rpm * 6.0))

    def publish_motor5_manual_step(self, step_deg: float) -> None:
        message = Float64()
        message.data = step_deg
        self.motor5_manual_step_publisher.publish(message)

    def set_motor5_zero(self) -> None:
        self.motor5_zero_publisher.publish(Empty())

    def publish_motor6(self, rpm: float) -> None:
        if rpm != 0.0:
            raise ValueError("Motor 6 manual speed is unavailable in CSP mode")
        self.motor6_publisher.publish(Empty())

    def publish_motor6_profile(self, rpm: float, acceleration: float, deceleration: float) -> None:
        message = Float64MultiArray()
        message.data = [rpm, acceleration, deceleration]
        self.motor6_profile_publisher.publish(message)

    def feedback_age(self, motor: str) -> float | None:
        stamp = self.feedback_times[motor]
        if stamp is None:
            return None
        return (self.get_clock().now() - stamp).nanoseconds / 1e9

    def feedback_is_fresh_for(self, motor: str) -> bool:
        age = self.feedback_age(motor)
        return age is not None and age <= FEEDBACK_STALE_S


class YuzuOperatorGui:
    def __init__(self, root: tk.Tk, node: YuzuOperatorNode) -> None:
        self.root = root
        self.node = node
        self.axis2_running = False
        self.axis2_command_rpm = 0.0
        self.motor6_running = False
        self.motor6_command_rpm = 0.0
        self.motor6_pending = None
        self.motor6_lease = None
        self.motor6_lease_request = None
        self.operation_conveyor_request = None
        self.operation_conveyor_target = None
        self.operation_pending_advance = False
        self.operation_snapshot = None
        self.operation_process = None
        self.operation_process_step = None
        self.operation_contour_file = None
        self.operation_auto_running = False
        self.operation_motor2_started = False
        self.operation_motor2_started_at = None
        self.operation_capture_after = None
        self.operation_capture_deadline = None
        self.operation_conveyor_deadline = None
        self.motor5_origin_rad = None

        root.title("Yuzu Peeler — Motor Operator")
        root.geometry("1750x900")
        root.minsize(1300, 760)
        root.protocol("WM_DELETE_WINDOW", self.close)

        style = ttk.Style()
        style.configure("Title.TLabel", font=("Sans", 18, "bold"))
        style.configure("Status.TLabel", font=("Sans", 11, "bold"))
        style.configure("Banner.TLabel", font=("Sans", 12, "bold"))

        scroll_container = ttk.Frame(root)
        scroll_container.pack(fill="both", expand=True)
        canvas = tk.Canvas(scroll_container, highlightthickness=0)
        scrollbar = ttk.Scrollbar(scroll_container, orient="vertical", command=canvas.yview)
        canvas.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side="right", fill="y")
        canvas.pack(side="left", fill="both", expand=True)
        outer = ttk.Frame(canvas, padding=16)
        canvas_window = canvas.create_window((0, 0), window=outer, anchor="nw")
        outer.bind("<Configure>", lambda _event: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda event: canvas.itemconfigure(canvas_window, width=event.width))
        canvas.bind_all("<MouseWheel>", lambda event: canvas.yview_scroll(int(-event.delta / 120), "units"))
        ttk.Label(outer, text="Yuzu Peeler Motor Control", style="Title.TLabel").pack(
            anchor="w"
        )
        ttk.Label(
            outer,
            text="SOFTWARE CONTROL ONLY — physical power cutoff is the emergency stop.",
            style="Banner.TLabel",
        ).pack(anchor="w", fill="x", pady=(4, 8))

        self.machine_banner = tk.Label(
            outer,
            text="BACKEND OFFLINE · waiting for motor feedback",
            anchor="w",
            padx=10,
            pady=8,
            bg="#5b6470",
            fg="white",
            font=("Sans", 12, "bold"),
        )
        self.machine_banner.pack(fill="x", pady=(0, 10))

        safety_row = ttk.Frame(outer)
        safety_row.pack(fill="x", pady=(0, 8))
        self.connection_text = tk.StringVar(value="No motor backends connected")
        ttk.Label(safety_row, textvariable=self.connection_text, style="Status.TLabel").pack(side="left")
        self.rotary_stop_button = tk.Button(
            safety_row,
            text="STOP ROTARY MOTORS · CONTROLLED STOP",
            command=self.stop_rotary_motors,
            bg="#b42318",
            fg="white",
            activebackground="#7a271a",
            activeforeground="white",
            font=("Sans", 12, "bold"),
            padx=12,
            pady=8,
            relief="raised",
        )
        self.rotary_stop_button.pack(side="right")

        notebook = ttk.Notebook(outer)
        notebook.pack(fill="both", expand=True)
        manual_tab = ttk.Frame(notebook, padding=4)
        operation_tab = ttk.Frame(notebook, padding=12)
        notebook.add(manual_tab, text="Manual control")
        notebook.add(operation_tab, text="Operation sequence")

        panels = ttk.Frame(manual_tab)
        panels.pack(fill="both", expand=True)
        for column in range(4):
            panels.columnconfigure(column, weight=1, uniform="motor_panels")
        panels.rowconfigure(0, weight=1)
        panels.rowconfigure(2, weight=1)

        self.step_buttons = {motor: [] for motor in range(1, 8)}
        self._build_motor1(panels)
        self._build_motor2(panels)
        self._build_motor3(panels)
        self._build_motor4(panels)
        self._build_motor5(panels)
        self._build_motor6(panels)
        self._build_motor7(panels)
        paired_controls = ttk.LabelFrame(panels, text="Motors 3 + 4 together", padding=8)
        paired_controls.grid(row=1, column=0, columnspan=4, sticky="ew", padx=4, pady=4)
        self.motor34_move = ttk.Button(
            paired_controls, text="Move Motor 3 + Motor 4 to entered targets",
            command=self.move_motor3_and_motor4,
        )
        self.motor34_move.pack(fill="x")
        paired_step_row = ttk.Frame(paired_controls)
        paired_step_row.pack(fill="x", padx=4, pady=(2, 0))
        ttk.Label(paired_step_row, text="Step Motors 3 + 4 together (uses each Step mm field)").pack(side="left")
        self.motor34_step_buttons = []
        for label, direction in (("Step −", -1), ("Step +", 1)):
            button = ttk.Button(paired_step_row, text=label,
                                command=lambda d=direction: self.step_motor3_and_motor4(d))
            button.pack(side="right", padx=(4, 0))
            self.motor34_step_buttons.append(button)
        self._build_operation_tab(operation_tab)

        self.details_visible = False
        self.details_button = ttk.Button(
            manual_tab, text="Show hardware & motion details ▾", command=self.toggle_motion_details
        )
        self.details_button.pack(anchor="w", pady=(10, 0))
        self.details_frame = self._build_motion_details(manual_tab)

        self.status_text = tk.StringVar(value="Commands are sent to guarded backends; completion is not reported by this GUI.")
        self.command_status_label = ttk.Label(
            outer, textvariable=self.status_text, wraplength=900
        )
        self.command_status_label.pack(
            fill="x", pady=(10, 0)
        )
        self.root.after(20, self.tick)

    def _build_operation_tab(self, parent: ttk.Frame) -> None:
        ttk.Label(
            parent,
            text="Run individual steps for testing. Enter measured Motor 7 transfer and Motor 1 drop targets before those steps. Capture saves the camera offset and contour; Operator inputs apply when each motion step starts.",
            style="Status.TLabel",
            wraplength=900,
        ).pack(anchor="w", pady=(0, 10))
        settings = ttk.LabelFrame(parent, text="Operator inputs", padding=10)
        settings.pack(fill="x", pady=(0, 10))
        fields = (
            ("Step 1 · Motor 6 positioning distance (mm)", f"{NOMINAL_PITCH_MM:.3f}"),
            ("Step 1 · Conveyor speed (mm/s)", f"{MOTOR6_DEFAULT_INDEX_SPEED_MM_S:.3f}"),
            ("Step 1 · Conveyor accel (rpm/s)", f"{MOTOR6_ACCELERATION_RPM_S:.1f}"),
            ("Step 1 · Conveyor decel (rpm/s)", f"{MOTOR6_ACCELERATION_RPM_S:.1f}"),
            ("Camera frame Motor 1 encoder (mm)", "204.0"),
            ("Motor 1 home (mm)", "0.0"),
            ("Motor 1 pickup mode", "Fixed encoder target"),
            ("Motor 1 pickup encoder (mm)", "234.0"),
            ("Motor 1 lift mode", "Lift by distance"),
            ("Motor 1 lift distance (mm)", "155.0"),
            ("Motor 1 lift to encoder (mm)", "155.0"),
            ("Motor 7 peeling area encoder (mm)", ""),
            ("Motor 7 partial retreat encoder (mm)", ""),
            ("Motor 1 drop standby encoder (mm)", ""),
            ("Motor 7 drop area encoder (mm)", ""),
            ("Motor 1 extra allowance (mm)", "0.0"),
            ("Motor 1 placement correction (mm, +down)", "0.0"),
            ("Fixed demo Y offset (mm)", "-30.0"),
            ("Fixed demo inset radius (mm)", "17.0"),
            ("Motor 3 center distance (mm)", "35.0"),
            ("Motor 4 center distance (mm)", "35.0"),
            ("Motor 3 peel speed (mm/s)", "40.0"),
            ("Motor 4 peel speed (mm/s)", "40.0"),
            ("Motor 3 contour correction (mm, +in)", "0.0"),
            ("Motor 4 contour correction (mm, +in)", "0.0"),
            ("Motor 3 top/bottom offset (mm, +in)", "0.0"),
            ("Motor 4 top/bottom offset (mm, +in)", "0.0"),
            ("Top/bottom offset fade (deg, 0=point)", "5"),
            ("Initial grip hold before sweep (s)", "0.0"),
            ("Motor 2 speed (rpm)", "250.0"),
            ("Motor 2 direction", "CCW"),
            ("Peel orbit mode", "Side start (0°)"),
            ("Motor 5 sweep speed (deg/s)", "10.0"),
            ("Motor 5 fade speed (deg/s)", "5.0"),
            ("Motor 3/4 peel lag limit (mm)", "5.0"),
        )
        self.operation_entries = {}
        for row, (label, default) in enumerate(fields):
            display_label = (label + " · backend fixed" if label.startswith("Step 1 · Motor 6 positioning distance")
                             else label)
            ttk.Label(settings, text=display_label).grid(row=row // 2, column=(row % 2) * 2, sticky="w", padx=4, pady=3)
            choices = {"Motor 1 pickup mode": ("Fixed encoder target", "Camera offset"),
                       "Motor 1 lift mode": ("Lift by distance", "Lift to encoder position"),
                       "Motor 2 direction": ("CCW", "CW"),
                       "Peel orbit mode": ("Side start (0°)", "Top start (−90°)")}
            entry = (ttk.Combobox(settings, width=18, values=choices[label], state="readonly")
                     if label in choices else ttk.Entry(settings, width=12))
            if label in choices:
                entry.set(default)
            else:
                entry.insert(0, default)
            if label.startswith("Step 1 · Motor 6"):
                entry.configure(state="readonly")
            entry.grid(row=row // 2, column=(row % 2) * 2 + 1, sticky="e", padx=4, pady=3)
            self.operation_entries[label] = entry
            if label in ("Motor 3 center distance (mm)", "Motor 4 center distance (mm)",
                         "Motor 3 contour correction (mm, +in)",
                         "Motor 4 contour correction (mm, +in)",
                         "Motor 3 top/bottom offset (mm, +in)",
                         "Motor 4 top/bottom offset (mm, +in)",
                         "Top/bottom offset fade (deg, 0=point)"):
                entry.bind("<KeyRelease>", self._refresh_operation_contour_plan)
                entry.bind("<FocusOut>", self._refresh_operation_contour_plan)
            if label == "Peel orbit mode":
                entry.bind("<<ComboboxSelected>>", self._refresh_operation_contour_plan)
        source_row = ttk.Frame(parent)
        source_row.pack(fill="x", pady=(0, 6))
        ttk.Label(source_row, text="Data source:").pack(side="left")
        self.operation_data_source = tk.StringVar(value="Camera snapshot")
        source_choice = ttk.Combobox(source_row, textvariable=self.operation_data_source,
                                     values=("Camera snapshot", "Fixed demo values"),
                                     state="readonly", width=20)
        source_choice.pack(side="left", padx=8)
        self.operation_snapshot_text = tk.StringVar(value="No cycle snapshot captured")
        self.operation_capture_button = ttk.Button(source_row, text="Capture snapshot",
                                                   command=self.operation_capture_snapshot_manual)
        self.operation_capture_button.pack(side="left")
        ttk.Label(source_row, textvariable=self.operation_snapshot_text).pack(side="left", padx=10)
        steps = (
            "1. Yuzu positioning — Motor 6 forward distance",
            "2. Capture camera offset and 72-ray contour after conveyor stops",
            "3. Yuzu placement — Motor 1 pierce using selected pickup mode",
            "4. Lift yuzu — Motor 1 use selected lift mode",
            "5. Transfer yuzu — Motor 7 to peeling area",
            "6. Rotate yuzu — Motor 2 selected direction",
            "7. Peeler setup — selected side/top start, slides retracted",
            "8. Peel contour — selected orbit, return, release, home",
            "9. Motor 7 partial retreat",
            "10. Motor 1 lower to drop standby",
            "11. Motor 7 transfer to drop area",
            "12. Motor 1 return home to release yuzu",
        )
        self.operation_steps = steps
        self.operation_step_index = 0
        self.operation_step_labels = []
        step_list = ttk.LabelFrame(parent, text="Sequence steps", padding=8)
        step_list.pack(fill="x", pady=(0, 8))
        for step in steps:
            label = ttk.Label(step_list, text=step)
            label.pack(anchor="w", pady=1)
            self.operation_step_labels.append(label)
        self.operation_step_text = tk.StringVar()
        ttk.Label(parent, textvariable=self.operation_step_text, wraplength=900).pack(anchor="w", pady=4)
        select_row = ttk.Frame(parent)
        select_row.pack(fill="x", pady=4)
        ttk.Label(select_row, text="Run one step:").pack(side="left")
        self.operation_selected_step = tk.StringVar(value=steps[0])
        ttk.Combobox(select_row, textvariable=self.operation_selected_step, values=steps,
                     state="readonly", width=82).pack(side="left", padx=8)
        self.operation_selected_button = ttk.Button(select_row, text="Execute selected step",
                                                    command=self.operation_run_selected)
        self.operation_selected_button.pack(side="left")
        buttons = ttk.Frame(parent)
        buttons.pack(fill="x", pady=(8, 0))
        self.operation_next_button = ttk.Button(buttons, text="Execute next step", command=self.operation_next)
        self.operation_next_button.pack(side="left")
        self.operation_full_button = ttk.Button(buttons, text="Run full sequence",
                                                command=self.operation_run_full)
        self.operation_full_button.pack(side="left", padx=8)
        ttk.Button(buttons, text="Reset sequence", command=self.operation_reset).pack(side="left", padx=8)
        ttk.Button(buttons, text="Stop motors", command=self.stop_rotary_motors).pack(side="right")
        plan_frame = ttk.LabelFrame(parent, text="Saved contour peel plan · no motor commands", padding=8)
        plan_frame.pack(fill="x", pady=(4, 10), before=step_list)
        self.operation_contour_plan_status = tk.StringVar(value="Capture a snapshot to show the planned path.")
        ttk.Label(plan_frame, textvariable=self.operation_contour_plan_status).pack(anchor="w", pady=(0, 4))
        columns = ("phase", "motor5", "motor3_rays", "motor3_mm", "motor4_rays", "motor4_mm")
        table_frame = ttk.Frame(plan_frame)
        table_frame.pack(fill="x")
        self.operation_contour_plan_tree = ttk.Treeview(table_frame, columns=columns,
                                                        show="headings", height=6)
        for name, heading, width in (
                ("phase", "Phase", 100), ("motor5", "Motor 5 (°)", 90),
                ("motor3_rays", "Motor 3 rays (°)", 135),
                ("motor3_mm", "Motor 3 (mm)", 105),
                ("motor4_rays", "Motor 4 rays (°)", 135),
                ("motor4_mm", "Motor 4 (mm)", 105)):
            self.operation_contour_plan_tree.heading(name, text=heading)
            self.operation_contour_plan_tree.column(name, width=width, anchor="center", stretch=True)
        plan_scroll = ttk.Scrollbar(table_frame, orient="vertical",
                                    command=self.operation_contour_plan_tree.yview)
        self.operation_contour_plan_tree.configure(yscrollcommand=plan_scroll.set)
        self.operation_contour_plan_tree.pack(side="left", fill="x", expand=True)
        plan_scroll.pack(side="right", fill="y")
        equation_frame = ttk.LabelFrame(plan_frame, text="Motor 3/4 distance command")
        equation_frame.pack(fill="x", pady=(8, 0))
        for equation in (
            "Camera travel θ = −Motor 5 angle (θ = 0° at side start; θ = 90° at top start).",
            "Motor 3 rays: 90° + θ and 90° − θ; Motor 4 rays: 270° + θ and 270° − θ (mod 360°).",
            "Average radius r = [√(dx₁² + dy₁²) + √(dx₂² + dy₂²)] / 2.",
            "Motor 3/4 target (mm) = center distance − (r + 3 mm camera inset)"
            " + contour correction + top/bottom offset × fade.",
            "Fade = max(0, 1 − |(−Motor 5 angle) − 90°| / fade angle);"
            " at 0° fade, offset applies only at −90°."
            " Peel depth is 0 mm.",
        ):
            ttk.Label(equation_frame, text=equation, wraplength=850,
                      justify="left").pack(anchor="w", padx=6, pady=1)
        self._update_operation_step_text()

    def _operation_value(self, label: str) -> str:
        return self.operation_entries[label].get()

    def _operation_orbit_mode(self) -> str:
        choice = self._operation_value("Peel orbit mode")
        modes = {"Side start (0°)": "side", "Top start (−90°)": "top"}
        if choice not in modes:
            raise ValueError("Peel orbit mode must be Side start or Top start")
        return modes[choice]

    def _operation_contour_plan_rows(self):
        """Calculate the displayed path from the saved contour and current inputs."""
        contour = self.operation_snapshot["contour"]
        motor3_center = float(self._operation_value("Motor 3 center distance (mm)"))
        motor4_center = float(self._operation_value("Motor 4 center distance (mm)"))
        motor3_offset = float(self._operation_value("Motor 3 contour correction (mm, +in)"))
        motor4_offset = float(self._operation_value("Motor 4 contour correction (mm, +in)"))
        motor3_grip = float(self._operation_value("Motor 3 top/bottom offset (mm, +in)"))
        motor4_grip = float(self._operation_value("Motor 4 top/bottom offset (mm, +in)"))
        fade = int(self._operation_value("Top/bottom offset fade (deg, 0=point)"))
        mode = self._operation_orbit_mode()
        options = dict(motor3_offset_mm=motor3_offset, motor4_offset_mm=motor4_offset)
        actions = build_step3_actions(
            contour, motor3_center, motor4_center, **options,
            motor3_initial_grip_offset_mm=motor3_grip,
            motor4_initial_grip_offset_mm=motor4_grip,
            initial_grip_fade_deg=fade, mode=mode)
        feed_rows = build_rows(contour, motor3_center, motor4_center, **options, mode=mode)
        feed_by_angle = {feed["motor5_deg"]: feed for feed in feed_rows}
        rows = [("Setup", f"{actions[0].motor5_deg:+.0f}", "—", "0.0000", "—", "0.0000")]
        start_feed = feed_by_angle[actions[1].motor5_deg]
        rows.append(("Initial grip", f"{actions[1].motor5_deg:+.0f}",
                     f"{start_feed['motor3_contour_angle_deg']:.0f}/{start_feed['motor3_mirror_angle_deg']:.0f}",
                     f"{actions[1].motor3_mm:.4f}",
                     f"{start_feed['motor4_contour_angle_deg']:.0f}/{start_feed['motor4_mirror_angle_deg']:.0f}",
                     f"{actions[1].motor4_mm:.4f}"))
        for action in actions[2:-3]:
            feed = feed_by_angle[action.motor5_deg]
            if action.motor5_deg != feed["motor5_deg"]:
                raise ValueError("Contour preview does not match the command plan")
            rows.append(("Feed start" if action.phase == "feed_start" else "Peel",
                         f"{action.motor5_deg:+.0f}",
                         f"{feed['motor3_contour_angle_deg']:.0f}/{feed['motor3_mirror_angle_deg']:.0f}",
                         f"{action.motor3_mm:.4f}",
                         f"{feed['motor4_contour_angle_deg']:.0f}/{feed['motor4_mirror_angle_deg']:.0f}",
                         f"{action.motor4_mm:.4f}"))
        rows.extend((("Return to release", f"{actions[-3].motor5_deg:+.0f}", "—",
                      f"{actions[-3].motor3_mm:.4f}", "—", f"{actions[-3].motor4_mm:.4f}"),
                     ("Retract", f"{actions[-2].motor5_deg:+.0f}", "—", "0.0000", "—", "0.0000"),
                     ("Return home", f"{actions[-1].motor5_deg:+.0f}", "—", "0.0000", "—", "0.0000")))
        return tuple(rows)

    def _refresh_operation_contour_plan(self, _event=None) -> None:
        tree = getattr(self, "operation_contour_plan_tree", None)
        if tree is None:
            return
        existing = tree.get_children()
        if existing:
            tree.delete(*existing)
        if self.operation_snapshot is None:
            self.operation_contour_plan_status.set("Capture a snapshot to show the planned path.")
            return
        try:
            rows = self._operation_contour_plan_rows()
        except (ValueError, TypeError, KeyError) as error:
            self.operation_contour_plan_status.set(f"Plan unavailable: {error}")
            return
        for row in rows:
            tree.insert("", "end", values=row)
        self.operation_contour_plan_status.set(
            f"{self.operation_snapshot['source']} snapshot: grip at {rows[1][1]}° and 20 contour feed targets, "
            f"then return to {rows[-3][1]}°, retract, and finish at origin. "
            "Editing blade inputs updates this preview.")

    def _motor1_max_mm(self) -> float:
        return getattr(self.node, "motor1_max_limit_mm", None) or AXIS1_DEFAULT_MAX_MM

    def _motor5_min_deg(self) -> float:
        value = getattr(self.node, "motor5_min_limit_deg", None)
        return MOTOR5_DEFAULT_MIN_ANGLE_DEG if value is None else value

    def _validate_motor1_targets(self, targets: dict) -> None:
        limit = self._motor1_max_mm()
        for name in ("home_position_mm", "insertion_target_mm", "lift_target_mm"):
            if targets[name] > limit + 1e-6:
                raise ValueError(f"Motor 1 {name} {targets[name]:.3f} mm exceeds applied {limit:g} mm maximum")

    def _set_entry_value(self, entry: ttk.Entry, value: str) -> None:
        entry.delete(0, tk.END)
        entry.insert(0, value)

    def _update_operation_step_text(self) -> None:
        for index, label in enumerate(self.operation_step_labels):
            if index == self.operation_step_index:
                label.configure(foreground="#0b5cad", font=("Sans", 10, "bold"))
            else:
                label.configure(foreground="#8a8a8a", font=("Sans", 10, "normal"))
        if self.operation_step_index >= len(self.operation_steps):
            self.operation_step_text.set("Sequence complete — reset to run another cycle.")
            self.operation_next_button.configure(state="disabled")
        else:
            self.operation_step_text.set(
                f"Ready: {self.operation_steps[self.operation_step_index]}"
            )
            self.operation_next_button.configure(state="normal")

    def operation_capture_snapshot(self, min_received_at: float = 0.0,
                                   show_error: bool = True) -> bool:
        try:
            if self.operation_data_source.get() == "Camera snapshot":
                now = time.monotonic()
                if (self.node.camera_offset is None or self.node.camera_contour is None
                        or now - self.node.camera_offset_at > 1.0
                        or now - self.node.camera_contour_at > 1.0
                        or self.node.camera_offset_at < min_received_at
                        or self.node.camera_contour_at < min_received_at
                        or abs(self.node.camera_offset_at - self.node.camera_contour_at) > 0.5):
                    raise ValueError("Need a fresh camera Y offset and 72-ray contour for the same visible fruit")
                offset = self.node.camera_offset
                contour = self.node.camera_contour
                source = "camera"
            else:
                offset = float(self._operation_value("Fixed demo Y offset (mm)"))
                radius = float(self._operation_value("Fixed demo inset radius (mm)"))
                if not math.isfinite(radius) or radius <= 0:
                    raise ValueError("Fixed demo inset radius must be positive")
                contour = tuple(value for angle in range(0, 360, 5)
                                for value in (angle, radius * math.sin(math.radians(angle)),
                                              radius * math.cos(math.radians(angle))))
                source = "fixed demo"
            ContourFeedProfile(contour)
            self.operation_snapshot = {"source": source, "offset": offset,
                                       "contour": tuple(contour), "captured_at": time.monotonic()}
            self._refresh_operation_contour_plan()
            self.operation_snapshot_text.set(f"Saved {source}: Y {offset:+.2f} mm, 72 rays")
            self.status_text.set("Camera offset and contour saved; motion inputs will be read when each step starts.")
            return True
        except (ValueError, TypeError) as error:
            self.operation_snapshot_error = str(error)
            if show_error:
                messagebox.showerror("Snapshot unavailable", str(error))
            return False

    def operation_capture_snapshot_manual(self) -> None:
        if (self.operation_auto_running or self.operation_process is not None
                or self.motor6_pending or self.operation_conveyor_request
                or self.axis2_running):
            self.status_text.set("Wait for the active operation before capturing a snapshot.")
            return
        if self.operation_conveyor_target is not None and not self._operation_conveyor_target_stopped():
            self.status_text.set("Wait for the conveyor to reach its stopped target before capturing.")
            return
        if self.operation_capture_snapshot() and self.operation_step_index < 2:
            self.operation_step_index = 2
            self.operation_selected_step.set(self.operation_steps[2])
            self._update_operation_step_text()

    def _operation_reference(self) -> Motor1CameraReference:
        return Motor1CameraReference(
            frame_center_position_mm=float(self._operation_value("Camera frame Motor 1 encoder (mm)")),
            home_position_mm=float(self._operation_value("Motor 1 home (mm)")),
            allowance_mm=float(self._operation_value("Motor 1 extra allowance (mm)")),
            placement_offset_mm=float(self._operation_value("Motor 1 placement correction (mm, +down)")),
        )

    def _operation_lift_inputs(self) -> tuple[float, float | None]:
        mode_entry = self.operation_entries.get("Motor 1 lift mode")
        mode = mode_entry.get() if mode_entry is not None else "Lift by distance"
        if mode == "Lift by distance":
            return float(self._operation_value("Motor 1 lift distance (mm)")), None
        if mode == "Lift to encoder position":
            return 155.0, float(self._operation_value("Motor 1 lift to encoder (mm)"))
        raise ValueError(f"Unknown Motor 1 lift mode: {mode}")

    def _operation_pickup_target(self) -> float | None:
        mode_entry = self.operation_entries.get("Motor 1 pickup mode")
        mode = mode_entry.get() if mode_entry is not None else "Camera offset"
        if mode == "Camera offset":
            return None
        if mode == "Fixed encoder target":
            return self._operation_absolute_target("Motor 1 pickup encoder (mm)", self._motor1_max_mm())
        raise ValueError(f"Unknown Motor 1 pickup mode: {mode}")

    def _operation_absolute_target(self, label: str, maximum: float) -> float:
        raw = self._operation_value(label).strip()
        if not raw:
            raise ValueError(f"Enter the measured {label} before running this step")
        value = float(raw)
        if not math.isfinite(value) or not 0 <= value <= maximum:
            raise ValueError(f"{label} must be within 0..{maximum:g} mm")
        return value

    def _operation_start_process(self, command: list[str], step: int, advance: bool) -> None:
        self.operation_process = subprocess.Popen(command, stdout=subprocess.PIPE,
                                                  stderr=subprocess.STDOUT, text=True)
        self.operation_process_step = (step, advance)
        self.status_text.set(f"Running {self.operation_steps[step]} — waiting for measured completion")

    def operation_run_selected(self) -> None:
        self._operation_run_step(self.operation_steps.index(self.operation_selected_step.get()), False)

    def operation_run_full(self) -> None:
        if self.operation_auto_running or self.operation_process is not None or self.motor6_pending:
            self.status_text.set("Wait for the current operation before starting a full sequence.")
            return
        if not all(self._operation_step_ready(step) for step in (0, 2, 4, 5, 6, 7, 8, 9, 10)):
            messagebox.showerror("Sequence not ready", "Motors 1–7 need fresh enabled feedback.")
            return
        if self.axis2_running:
            messagebox.showerror("Sequence not ready", "Stop Motor 2 before starting a full sequence.")
            return
        try:
            home_mm = float(self._operation_value("Motor 1 home (mm)"))
            lift, lift_target = self._operation_lift_inputs()
            self._validate_motor1_targets(self._operation_reference().targets(
                0.0, lift, lift_target, self._operation_pickup_target()))
            peel = self._operation_absolute_target("Motor 7 peeling area encoder (mm)", self._motor7_max_mm())
            retreat = self._operation_absolute_target("Motor 7 partial retreat encoder (mm)", self._motor7_max_mm())
            drop = self._operation_absolute_target("Motor 7 drop area encoder (mm)", self._motor7_max_mm())
            standby = self._operation_absolute_target("Motor 1 drop standby encoder (mm)", self._motor1_max_mm())
            clearance = (self.node.motor7_clearance_max_mm if self.node.motor7_clearance_max_mm is not None
                         else MOTOR7_DEFAULT_MOTOR1_CLEARANCE_MM)
            if not peel > retreat > drop:
                raise ValueError("Motor 7 targets must decrease: peeling area > partial retreat > drop area")
            if standby > clearance:
                raise ValueError(f"Motor 1 drop standby must be at or below Motor 7 clearance {clearance:g} mm")
            positions = (self.node.axis1_position_m, self.node.motor3_position_m,
                         self.node.motor4_position_m, self.node.motor5_position_rad,
                         self.node.motor5_zero_position_rad)
            if any(value is None for value in positions):
                raise ValueError("Motor position or Motor 5 runtime zero is unavailable")
            if abs(self.node.axis1_position_m * 1000.0 - home_mm) > 0.1:
                raise ValueError(f"Motor 1 must start at home {home_mm:.3f} mm; measured {self.node.axis1_position_m * 1000:.3f} mm")
            if abs(self.node.motor3_position_m * 1000.0) > 0.05 or abs(self.node.motor4_position_m * 1000.0) > 0.05:
                raise ValueError("Motors 3 and 4 must start retracted at 0 mm")
            if abs(math.degrees(self.node.motor5_position_rad - self.node.motor5_zero_position_rad)) > 0.1:
                raise ValueError("Motor 5 must start at its operator-set runtime zero")
            status = self.node.motor6_index_status
            if not (self.node.motor6_status_fresh() and status.get("stopped")
                    and status.get("state") in ("ready", "unreferenced")):
                raise ValueError("Conveyor must be stopped and ready to index")
        except ValueError as error:
            messagebox.showerror("Sequence not ready", str(error))
            return
        self.operation_snapshot = None
        self.operation_snapshot_text.set("Waiting for conveyor, then camera capture")
        self.operation_step_index = 0
        self.operation_conveyor_target = None
        self.operation_capture_after = None
        self.operation_capture_deadline = None
        self.operation_conveyor_deadline = time.monotonic() + 30.0
        self.operation_auto_running = True
        self.operation_motor2_started = False
        self.operation_motor2_started_at = None
        self._update_operation_step_text()
        self._operation_run_step(0, True)
        if self.operation_conveyor_request is None:
            self._stop_full_sequence("Conveyor index did not start")

    def _stop_full_sequence(self, reason: str) -> None:
        self.operation_auto_running = False
        if self.operation_process is not None and self.operation_process.poll() is None:
            self.operation_process.send_signal(signal.SIGINT)
        self._stop_operation_motor2()
        self.operation_capture_after = None
        self.operation_capture_deadline = None
        self.operation_conveyor_deadline = None
        self.status_text.set(f"Full sequence stopped: {reason}")

    def _advance_full_sequence(self) -> None:
        if not self.operation_auto_running:
            return
        if self.operation_process is not None or self.motor6_pending or self.operation_conveyor_request:
            return
        step = self.operation_step_index
        if step == 0:
            self._stop_full_sequence("Conveyor indexing did not complete")
            return
        if step >= len(self.operation_steps):
            self.operation_auto_running = False
            self.status_text.set("Full sequence complete; all commanded steps confirmed by feedback.")
            return
        if step in (6, 7) and self.operation_motor2_started:
            if not self.axis2_running or not self._operation_step_ready(5):
                self._stop_full_sequence("Motor 2 stopped or lost enabled feedback before peeling")
                return
            measured = self.node.axis2_velocity_rad_s
            target = abs(self.axis2_command_rpm)
            direction = math.copysign(1.0, self.axis2_command_rpm)
            if measured is None or measured * 30.0 / math.pi * direction < target * 0.9:
                if time.monotonic() - self.operation_motor2_started_at > 3.0:
                    self._stop_full_sequence("Motor 2 did not reach rotation speed before peeler setup/peeling")
                return
        if step == 1:
            if not self._operation_conveyor_ready():
                status = self.node.motor6_index_status
                if (not self.node.motor6_status_fresh()
                        or status.get("state") in ("interrupted", "fault", "error")
                        or time.monotonic() > self.operation_conveyor_deadline):
                    self._stop_full_sequence("Conveyor did not reach stopped index target")
                return
            now = time.monotonic()
            if self.operation_capture_after is None:
                self.operation_capture_after = now
                self.operation_capture_deadline = now + 10.0
                self.status_text.set("Conveyor stopped; waiting for a new camera offset and contour")
                return
            if now > self.operation_capture_deadline:
                self._stop_full_sequence("No valid camera snapshot within 10 seconds after conveyor stopped")
                return
            if self.operation_data_source.get() == "Camera snapshot":
                if (self.node.camera_offset_at < self.operation_capture_after
                        or self.node.camera_contour_at < self.operation_capture_after):
                    return
            if not self.operation_capture_snapshot(self.operation_capture_after, show_error=False):
                if self.operation_snapshot_error.startswith("Need a fresh camera"):
                    return
                self._stop_full_sequence(self.operation_snapshot_error)
                return
            self.operation_step_index = 2
            self._update_operation_step_text()
            return
        self._operation_run_step(step, True)
        if self.operation_process is None and self.operation_step_index == step:
            self._stop_full_sequence("Step did not start; check the operation message")

    def _operation_step_ready(self, step: int) -> bool:
        motors = {0: (6,), 1: (), 2: (1,), 3: (1,), 4: (1, 7),
                  5: (2,), 6: (3, 4, 5), 7: (2, 3, 4, 5),
                  8: (1, 7), 9: (1,), 10: (1, 7), 11: (1,)}[step]
        return all(self.node.feedback_is_fresh_for(f"motor{motor}")
                   and self.node.drive_status[f"motor{motor}"] is not None
                   and (self.node.drive_status[f"motor{motor}"] & OPERATION_ENABLED_MASK)
                   == OPERATION_ENABLED_VALUE for motor in motors)

    def operation_reset(self) -> None:
        if (self.operation_auto_running or self.operation_process is not None
                or self.operation_conveyor_request or self.operation_motor2_started):
            self.status_text.set("Wait for the active operation to finish before resetting.")
            return
        self.operation_conveyor_request = None
        self.operation_conveyor_target = None
        self.operation_snapshot = None
        self.operation_snapshot_text.set("No cycle snapshot captured")
        self._refresh_operation_contour_plan()
        self.operation_step_index = 0
        self._update_operation_step_text()
        self.status_text.set("Operation sequence reset; no motion command was sent.")

    def operation_next(self) -> None:
        self._operation_run_step(self.operation_step_index, True)

    def _operation_run_step(self, step: int, advance: bool) -> None:
        if self.operation_auto_running and not advance:
            self.status_text.set("Wait for the full sequence to finish before running an individual step.")
            return
        if not self._operation_step_ready(step):
            self.status_text.set("Selected step requires fresh feedback and enabled drives for its motors.")
            return
        if self.operation_process is not None or self.motor6_pending or self.operation_conveyor_request:
            self.status_text.set("Wait for the active operation to finish.")
            return
        if advance and not self._operation_conveyor_ready():
            self.status_text.set("Wait for the indexed conveyor step to finish.")
            return
        if step == 0:
            try:
                speed = float(self._operation_value("Step 1 · Conveyor speed (mm/s)"))
                acceleration = float(self._operation_value("Step 1 · Conveyor accel (rpm/s)"))
                deceleration = float(self._operation_value("Step 1 · Conveyor decel (rpm/s)"))
            except ValueError as error:
                messagebox.showerror("Invalid conveyor profile", str(error))
                return
            if self.step_motor6(1, speed, acceleration, deceleration):
                self.operation_conveyor_request = self.motor6_pending["id"]
                self.operation_pending_advance = advance
            return
        if step == 1:
            if self.operation_conveyor_target is not None and not self._operation_conveyor_target_stopped():
                self.status_text.set("Wait for the conveyor to stop before capturing the fruit.")
                return
            if self.operation_capture_snapshot():
                if advance or step >= self.operation_step_index:
                    self.operation_step_index = 2
                    self._update_operation_step_text()
            return
        pickup_mode = self.operation_entries.get("Motor 1 pickup mode")
        pickup_fixed = step in (2, 3) and pickup_mode is not None and pickup_mode.get() == "Fixed encoder target"
        if (self.operation_snapshot is None or (step == 7 and "contour" not in self.operation_snapshot)) and step in (2, 3, 7) and not pickup_fixed:
            if self.operation_data_source.get() == "Fixed demo values":
                if not self.operation_capture_snapshot():
                    return
            else:
                messagebox.showerror("No cycle snapshot", "Capture the visible fruit before contour peeling, or select fixed demo values.")
                return
        try:
            if step in (2, 3, 11):
                offset = self.operation_snapshot["offset"] if self.operation_snapshot is not None else 0.0
                lift, lift_target = self._operation_lift_inputs()
                saved_reference = (self.operation_snapshot.get("placement_reference")
                                   if self.operation_snapshot is not None else None)
                reference = (saved_reference if step == 3 else None) or self._operation_reference()
                fixed_pickup = (self.operation_snapshot.get("insertion_target_mm")
                                if step == 3 and self.operation_snapshot is not None
                                else self._operation_pickup_target())
                targets = reference.targets(offset, lift, lift_target, fixed_pickup)
                self._validate_motor1_targets(targets)
                part = {2: "insert", 3: "lift", 11: "home"}[step]
                if part in ("insert", "lift"):
                    expected = (targets["home_position_mm"] if part == "insert"
                                else targets["insertion_target_mm"])
                    measured = (None if self.node.axis1_position_m is None
                                else self.node.axis1_position_m * 1000.0)
                    if measured is None or abs(measured - expected) > 0.1:
                        raise ValueError(
                            f"Motor 1 must be at {expected:.3f} mm before {part}; "
                            f"measured {measured:.3f} mm. Move it to the required start position first."
                            if measured is not None else "Motor 1 position feedback is unavailable")
                command = [sys.executable, "-u", "-m", "motor_controller.yuzu_motor1_reference_cli",
                           "--y-offset-mm", str(offset), "--frame-center-mm", str(reference.frame_center_position_mm),
                           "--home-mm", str(reference.home_position_mm), "--allowance-mm", str(reference.allowance_mm),
                           "--placement-offset-mm", str(reference.placement_offset_mm),
                           "--max-position-mm", str(self._motor1_max_mm()),
                           "--step", part, "--execute"]
                command.extend(("--lift-mm", str(lift)) if lift_target is None
                               else ("--lift-target-mm", str(lift_target)))
                if fixed_pickup is not None:
                    command.extend(("--insertion-target-mm", str(fixed_pickup)))
                if step == 2:
                    if self.operation_snapshot is None:
                        self.operation_snapshot = {"offset": offset, "source": "fixed pickup"}
                    self.operation_snapshot["placement_reference"] = reference
                    self.operation_snapshot["insertion_target_mm"] = targets["insertion_target_mm"]
            elif step in (4, 8, 9, 10):
                label = {4: "Motor 7 peeling area encoder (mm)",
                         8: "Motor 7 partial retreat encoder (mm)",
                         9: "Motor 1 drop standby encoder (mm)",
                         10: "Motor 7 drop area encoder (mm)"}[step]
                motor = 1 if step == 9 else 7
                maximum = self._motor1_max_mm() if motor == 1 else self._motor7_max_mm()
                target = self._operation_absolute_target(label, maximum)
                clearance = (self.node.motor7_clearance_max_mm if self.node.motor7_clearance_max_mm is not None
                             else MOTOR7_DEFAULT_MOTOR1_CLEARANCE_MM)
                if motor == 7:
                    if self.node.axis1_position_m is None or self.node.axis1_position_m * 1000 > clearance + 0.1:
                        raise ValueError(f"Motor 1 must be within 0..{clearance:g} mm before Motor 7 moves")
                command = [sys.executable, "-u", "-m", "motor_controller.yuzu_absolute_move_cli",
                           "--motor", str(motor), "--target-mm", str(target),
                           "--max-mm", str(maximum), "--motor1-clearance-mm", str(clearance)]
            elif step == 5:
                if self.axis2_running:
                    raise ValueError("Motor 2 is already rotating; stop it before starting this step")
                if self.node.motor2_publisher.get_subscription_count() == 0:
                    raise ValueError("Motor 2 guarded backend is not running")
                rpm = checked_axis2_rpm(float(self._operation_value("Motor 2 speed (rpm)")))
                if rpm <= 0.0:
                    raise ValueError("Motor 2 rotation speed must be greater than zero")
                direction = self._operation_value("Motor 2 direction")
                if direction not in ("CCW", "CW"):
                    raise ValueError("Motor 2 direction must be CCW or CW")
                acceleration, deceleration = checked_rotary_ramp(
                    float(self.axis2_accel_entry.get()), float(self.axis2_decel_entry.get()),
                    AXIS2_ACCELERATION_RPM_S, rpm)
                self.axis2_command_rpm = -rpm if direction == "CW" else rpm
                self.axis2_running = True
                self.operation_motor2_started = True
                self.operation_motor2_started_at = time.monotonic()
                self.node.publish_axis2_profile(self.axis2_command_rpm, acceleration, deceleration)
                if advance or step >= self.operation_step_index:
                    self.operation_step_index = step + 1
                    self._update_operation_step_text()
                self.status_text.set(f"Motor 2 {direction} rotation requested at {rpm:.1f} rpm; watchdog active.")
                return
            elif step == 6:
                orbit_mode = self._operation_orbit_mode()
                setup_speed = float(self._operation_value("Motor 5 sweep speed (deg/s)"))
                if not math.isfinite(setup_speed) or not 1.0 <= setup_speed <= MAX_SWEEP_SPEED_DEG_S:
                    raise ValueError(f"Motor 5 sweep speed must be 1..{MAX_SWEEP_SPEED_DEG_S:g} deg/s")
                if orbit_mode == "top" and self._motor5_min_deg() > -90.0:
                    raise ValueError("Motor 5 CCW limit must be at or below −90° for top-start setup")
                command = [sys.executable, "-u", "-m", "motor_controller.peeling_contour_executor",
                           "--phase", "setup", "--orbit-mode", orbit_mode,
                           "--sweep-speed-deg-s", str(setup_speed), "--execute"]
            elif step == 7:
                orbit_mode = self._operation_orbit_mode()
                minimum_needed = -100.0 if orbit_mode == "side" else -90.0
                if self._motor5_min_deg() > minimum_needed:
                    raise ValueError(f"Motor 5 CCW limit must be at or below −{abs(minimum_needed):g}° for this peel path")
                motor3_center = float(self._operation_value("Motor 3 center distance (mm)"))
                motor4_center = float(self._operation_value("Motor 4 center distance (mm)"))
                motor3_speed = float(self._operation_value("Motor 3 peel speed (mm/s)"))
                motor4_speed = float(self._operation_value("Motor 4 peel speed (mm/s)"))
                if not all(math.isfinite(speed) and MOTOR3_4_MIN_VELOCITY_MM_S <= speed <= MOTOR3_4_VELOCITY_MM_S
                           for speed in (motor3_speed, motor4_speed)):
                    raise ValueError("Motor 3/4 peel speeds must be 0.1..40 mm/s")
                motor3_offset = float(self._operation_value("Motor 3 contour correction (mm, +in)"))
                motor4_offset = float(self._operation_value("Motor 4 contour correction (mm, +in)"))
                motor3_grip = float(self._operation_value("Motor 3 top/bottom offset (mm, +in)"))
                motor4_grip = float(self._operation_value("Motor 4 top/bottom offset (mm, +in)"))
                fade = int(self._operation_value("Top/bottom offset fade (deg, 0=point)"))
                grip_hold_s = float(self._operation_value("Initial grip hold before sweep (s)"))
                if not math.isfinite(grip_hold_s) or not 0.0 <= grip_hold_s <= 30.0:
                    raise ValueError("Initial grip hold must be 0..30 seconds")
                speed = float(self._operation_value("Motor 5 sweep speed (deg/s)"))
                if not 1.0 <= speed <= MAX_SWEEP_SPEED_DEG_S:
                    raise ValueError(f"Motor 5 sweep speed must be 1..{MAX_SWEEP_SPEED_DEG_S:g} deg/s")
                fade_speed = float(self._operation_value("Motor 5 fade speed (deg/s)"))
                if not math.isfinite(fade_speed) or not 1.0 <= fade_speed <= speed:
                    raise ValueError("Motor 5 fade speed must be 1..normal sweep speed")
                lag_limit_mm = float(self._operation_value("Motor 3/4 peel lag limit (mm)"))
                if not math.isfinite(lag_limit_mm) or not 0.1 <= lag_limit_mm <= 10.0:
                    raise ValueError("Motor 3/4 peel lag limit must be 0.1..10 mm")
                build_step3_actions(self.operation_snapshot["contour"], motor3_center, motor4_center,
                                    motor3_offset_mm=motor3_offset,
                                    motor4_offset_mm=motor4_offset,
                                    motor3_initial_grip_offset_mm=motor3_grip,
                                    motor4_initial_grip_offset_mm=motor4_grip,
                                    initial_grip_fade_deg=fade, mode=orbit_mode)
                with tempfile.NamedTemporaryFile("w", suffix=".json", prefix="yuzu_contour_",
                                                 delete=False) as handle:
                    json.dump(self.operation_snapshot["contour"], handle)
                    self.operation_contour_file = handle.name
                command = [sys.executable, "-u", "-m", "motor_controller.peeling_contour_executor",
                           "--phase", "peel", "--orbit-mode", orbit_mode,
                           "--contour-file", self.operation_contour_file,
                           "--motor3-center-mm", str(motor3_center),
                           "--motor4-center-mm", str(motor4_center),
                           "--motor3-speed-mm-s", str(motor3_speed),
                           "--motor4-speed-mm-s", str(motor4_speed),
                           "--motor3-offset-mm", str(motor3_offset),
                           "--motor4-offset-mm", str(motor4_offset),
                           "--motor3-top-bottom-offset-mm", str(motor3_grip),
                           "--motor4-top-bottom-offset-mm", str(motor4_grip),
                           "--top-bottom-fade-deg", str(fade),
                           "--initial-grip-hold-s", str(grip_hold_s),
                           "--contour-lag-limit-mm", str(lag_limit_mm),
                           "--fade-sweep-speed-deg-s", str(fade_speed),
                           "--sweep-speed-deg-s", str(speed), "--execute"]
            else:
                return
            self._operation_start_process(command, step, advance)
        except (ValueError, OSError, TypeError) as error:
            if self.operation_contour_file:
                try:
                    os.unlink(self.operation_contour_file)
                except OSError:
                    pass
                self.operation_contour_file = None
            self.status_text.set(f"Operation rejected: {error}")
            messagebox.showerror("Operation rejected", str(error))

    def _stop_operation_motor2(self) -> None:
        if self.operation_motor2_started:
            self.operation_motor2_started = False
            self.operation_motor2_started_at = None
            self.axis2_running = False
            self.axis2_command_rpm = 0.0
            for _ in range(5):
                self.node.publish_axis2(0.0)

    def _build_motor1(self, parent: ttk.Frame) -> None:
        frame = ttk.LabelFrame(parent, text="Motor 1 — Vertical position", padding=12)
        frame.grid(row=0, column=0, sticky="nsew", padx=4, pady=4)
        ttk.Label(frame, text="Top home = 0 mm · larger targets lower the slider · hardware range 0–400 mm").pack(anchor="w")
        limit_row = ttk.Frame(frame)
        limit_row.pack(fill="x", pady=(4, 0))
        ttk.Label(limit_row, text="Max down (mm)").pack(side="left")
        self.axis1_max_entry = ttk.Entry(limit_row, width=10)
        self.axis1_max_entry.insert(0, f"{AXIS1_DEFAULT_MAX_MM:g}")
        self.axis1_max_entry.pack(side="left", padx=6)
        self.axis1_limit_apply = ttk.Button(limit_row, text="Apply limit", command=self.apply_motor1_limit)
        self.axis1_limit_apply.pack(side="left")
        self.axis1_limit_status = tk.StringVar(value=f"Applied: {AXIS1_DEFAULT_MAX_MM:g} mm default")
        ttk.Label(frame, textvariable=self.axis1_limit_status).pack(anchor="w")
        speed_row = ttk.Frame(frame)
        speed_row.pack(fill="x", pady=(4, 0))
        ttk.Label(speed_row, text="Speed cap (mm/s)").pack(side="left")
        self.axis1_speed_entry = ttk.Entry(speed_row, width=10)
        self.axis1_speed_entry.insert(0, f"{AXIS1_VELOCITY_MM_S:g}")
        self.axis1_speed_entry.pack(side="left", padx=6)
        self.axis1_speed_apply = ttk.Button(speed_row, text="Apply speed",
                                            command=self.apply_motor1_speed)
        self.axis1_speed_apply.pack(side="left")
        self.axis1_speed_status = tk.StringVar(value=f"Default: {AXIS1_VELOCITY_MM_S:g} mm/s")
        ttk.Label(frame, textvariable=self.axis1_speed_status).pack(anchor="w")
        ttk.Label(frame, text="Step size: 0.0012 mm hardware count · default 1 mm").pack(anchor="w")
        ttk.Label(
            frame,
            text=f"Accel/decel: {AXIS1_ACCELERATION_MM_S2:.0f} mm/s² · speed range >0..600 mm/s",
        ).pack(anchor="w")
        self.axis1_feedback = tk.StringVar(value="Feedback: —")
        ttk.Label(frame, textvariable=self.axis1_feedback, style="Status.TLabel").pack(
            anchor="w", pady=(10, 12)
        )
        row = ttk.Frame(frame)
        row.pack(fill="x")
        ttk.Label(row, text="Target (mm)").pack(side="left")
        self.axis1_entry = ttk.Entry(row, width=12)
        self.axis1_entry.insert(0, "0.0")
        self.axis1_entry.pack(side="right")
        step_row = ttk.Frame(frame); step_row.pack(fill="x", pady=(4, 0))
        ttk.Label(step_row, text="Step (mm)").pack(side="left")
        self.axis1_step_entry = ttk.Entry(step_row, width=12); self.axis1_step_entry.insert(0, "1.0"); self.axis1_step_entry.pack(side="right")
        for label, direction in ((">", 1), ("<", -1)):
            button = ttk.Button(step_row, text=label, width=3, command=lambda d=direction: self.step_axis1(d))
            button.pack(side="right", padx=(2, 0) if direction > 0 else (0, 0))
            self.step_buttons[1].append(button)
        self.axis1_move = ttk.Button(frame, text="Move Motor 1", command=self.move_axis1)
        self.axis1_move.pack(fill="x", pady=(12, 6))
        self.axis1_park = ttk.Button(
            frame, text="Return to top (0 mm)", command=self.park_axis1
        )
        self.axis1_park.pack(fill="x")

    def _build_motor2(self, parent: ttk.Frame) -> None:
        frame = ttk.LabelFrame(parent, text="Motor 2 — Yuzu rotation", padding=12)
        frame.grid(row=2, column=0, sticky="nsew", padx=4, pady=4)
        ttk.Label(frame, text=f"Operating speed cap: {AXIS2_GUI_MAX_RPM:.1f} rpm").pack(anchor="w")
        ttk.Label(frame, text="Acc/dec: 832 rpm/s at speed cap · 0.5 s ramp (adjustable, guarded)").pack(anchor="w")
        self.axis2_feedback = tk.StringVar(value="Feedback: —")
        ttk.Label(frame, textvariable=self.axis2_feedback, style="Status.TLabel").pack(
            anchor="w", pady=(10, 12)
        )
        row = ttk.Frame(frame)
        row.pack(fill="x")
        ttk.Label(row, text="Speed (rpm)").pack(side="left")
        self.axis2_entry = ttk.Entry(row, width=12)
        self.axis2_entry.insert(0, "250.0")
        self.axis2_entry.pack(side="right")
        profile = ttk.Frame(frame)
        profile.pack(fill="x", pady=(4, 0))
        ttk.Label(profile, text="Acc / dec (rpm/s)").pack(side="left")
        self.axis2_accel_entry = ttk.Entry(profile, width=7)
        self.axis2_accel_entry.insert(0, f"{AXIS2_ACCELERATION_RPM_S:.1f}")
        self.axis2_accel_entry.pack(side="right", padx=(3, 0))
        self.axis2_decel_entry = ttk.Entry(profile, width=7)
        self.axis2_decel_entry.insert(0, f"{AXIS2_ACCELERATION_RPM_S:.1f}")
        self.axis2_decel_entry.pack(side="right")
        self.axis2_direction = tk.IntVar(value=-1)
        directions = ttk.Frame(frame)
        directions.pack(fill="x", pady=(8, 4))
        ttk.Radiobutton(
            directions, text="CW (−)", variable=self.axis2_direction, value=-1
        ).pack(side="left")
        ttk.Radiobutton(
            directions, text="CCW (+)", variable=self.axis2_direction, value=1
        ).pack(side="right")
        self.axis2_start = ttk.Button(frame, text="Start Motor 2", command=self.start_axis2)
        self.axis2_start.pack(fill="x", pady=(8, 6))
        self.axis2_stop = ttk.Button(frame, text="Stop Motor 2", command=self.stop_axis2)
        self.axis2_stop.pack(fill="x")

    def _build_motor7(self, parent: ttk.Frame) -> None:
        frame = ttk.LabelFrame(parent, text="Motor 7 — Pickup transfer slider", padding=12)
        frame.grid(row=0, column=3, sticky="nsew", padx=4, pady=4)
        ttk.Label(frame, text="0 home at conveyor · + toward peeler").pack(anchor="w")
        ttk.Label(frame, text="Absolute travel: 0–400 mm").pack(anchor="w")
        limit_row = ttk.Frame(frame)
        limit_row.pack(fill="x", pady=(4, 0))
        ttk.Label(limit_row, text="Max (mm)").pack(side="left")
        self.motor7_max_entry = ttk.Entry(limit_row, width=10)
        self.motor7_max_entry.insert(0, f"{MOTOR7_MAX_POSITION_MM:g}")
        self.motor7_max_entry.pack(side="right", padx=(4, 0))
        self.motor7_limit_apply = ttk.Button(limit_row, text="Apply limit", command=self.apply_motor7_limit)
        self.motor7_limit_apply.pack(side="right")
        self.motor7_limit_status = tk.StringVar(value="Default: 0–400 mm · awaiting guard")
        ttk.Label(frame, textvariable=self.motor7_limit_status).pack(anchor="w")
        clearance_row = ttk.Frame(frame)
        clearance_row.pack(fill="x", pady=(4, 0))
        ttk.Label(clearance_row, text="M1 clearance max (mm)").pack(side="left")
        self.motor7_clearance_entry = ttk.Entry(clearance_row, width=8)
        self.motor7_clearance_entry.insert(0, f"{MOTOR7_DEFAULT_MOTOR1_CLEARANCE_MM:g}")
        self.motor7_clearance_entry.pack(side="right", padx=(4, 0))
        self.motor7_clearance_apply = ttk.Button(clearance_row, text="Apply", command=self.apply_motor7_clearance)
        self.motor7_clearance_apply.pack(side="right")
        self.motor7_clearance_status = tk.StringVar(value="M1 must be 0–150 mm to move M7")
        ttk.Label(frame, textvariable=self.motor7_clearance_status).pack(anchor="w")
        speed_row = ttk.Frame(frame)
        speed_row.pack(fill="x", pady=(4, 0))
        ttk.Label(speed_row, text="Speed (mm/s)").pack(side="left")
        self.motor7_speed_entry = ttk.Entry(speed_row, width=10)
        self.motor7_speed_entry.insert(0, f"{MOTOR7_DEFAULT_SPEED_MM_S:g}")
        self.motor7_speed_entry.pack(side="right", padx=(4, 0))
        self.motor7_speed_apply = ttk.Button(speed_row, text="Apply speed", command=self.apply_motor7_speed)
        self.motor7_speed_apply.pack(side="right")
        self.motor7_speed_status = tk.StringVar(value="Default: 450 mm/s · awaiting guard")
        ttk.Label(frame, textvariable=self.motor7_speed_status).pack(anchor="w")
        ttk.Label(frame, text="Speed 0.1–600 mm/s · Acc/dec 225 mm/s²").pack(anchor="w")
        self.motor7_feedback = tk.StringVar(value="Waiting for Motor 7 feedback")
        ttk.Label(frame, textvariable=self.motor7_feedback, style="Status.TLabel", wraplength=360).pack(anchor="w", pady=(6, 4))
        row = ttk.Frame(frame)
        row.pack(fill="x")
        ttk.Label(row, text="Target (mm)").pack(side="left")
        self.motor7_entry = ttk.Entry(row, width=12)
        self.motor7_entry.insert(0, "0.0")
        self.motor7_entry.pack(side="right")
        step_row = ttk.Frame(frame)
        step_row.pack(fill="x", pady=(4, 0))
        ttk.Label(step_row, text="Step (mm)").pack(side="left")
        self.motor7_step_entry = ttk.Entry(step_row, width=8)
        self.motor7_step_entry.insert(0, "1.0")
        self.motor7_step_entry.pack(side="right")
        for label, direction in ((">", 1), ("<", -1)):
            button = ttk.Button(step_row, text=label, width=3, command=lambda d=direction: self.step_motor7(d))
            button.pack(side="right", padx=(4, 0))
            self.step_buttons[7].append(button)
        self.motor7_move = ttk.Button(frame, text="Move Motor 7", command=self.move_motor7)
        self.motor7_move.pack(fill="x", pady=(8, 4))
        self.motor7_home = ttk.Button(frame, text="Return to home (0 mm)", command=self.home_motor7)
        self.motor7_home.pack(fill="x")

    def _build_motor4(self, parent: ttk.Frame) -> None:
        frame = ttk.LabelFrame(parent, text="Motor 4 — Peeling depth · slave 2 / Axis 1", padding=12)
        frame.grid(row=0, column=2, sticky="nsew", padx=4, pady=4)
        ttk.Label(frame, text=f"Limits: 0–{MOTOR4_MAX_MM:g} mm absolute").pack(anchor="w")
        ttk.Label(frame, text="Step size: 0.0001 mm hardware count · default 1 mm").pack(anchor="w")
        ttk.Label(frame, text="Speed range: 0.1–40 mm/s · accel/decel 200 mm/s²").pack(anchor="w")
        speed_row = ttk.Frame(frame); speed_row.pack(fill="x", pady=(4, 0))
        ttk.Label(speed_row, text="Speed (mm/s)").pack(side="left")
        self.motor4_speed_entry = ttk.Entry(speed_row, width=10)
        self.motor4_speed_entry.insert(0, "40.0")
        self.motor4_speed_entry.pack(side="right")
        self.motor4_speed_apply = ttk.Button(frame, text="Apply Motor 4 speed",
                                              command=lambda: self.apply_slide_speed(4))
        self.motor4_speed_apply.pack(fill="x", pady=(2, 4))
        ttk.Label(frame, text="Move only after confirming the mechanism is clear").pack(anchor="w")
        self.motor4_feedback = tk.StringVar(value="Feedback: —")
        ttk.Label(frame, textvariable=self.motor4_feedback, style="Status.TLabel").pack(
            anchor="w", pady=(10, 12)
        )
        self.motor4_travel = ttk.Progressbar(frame, maximum=MOTOR4_MAX_MM, mode="determinate")
        self.motor4_travel.pack(fill="x", pady=(0, 8))
        row = ttk.Frame(frame)
        row.pack(fill="x")
        ttk.Label(row, text="Target (mm)").pack(side="left")
        self.motor4_entry = ttk.Entry(row, width=12)
        self.motor4_entry.insert(0, "0.500")
        self.motor4_entry.pack(side="right")
        step_row = ttk.Frame(frame); step_row.pack(fill="x", pady=(4, 0))
        ttk.Label(step_row, text="Step (mm)").pack(side="left")
        self.motor4_step_entry = ttk.Entry(step_row, width=12); self.motor4_step_entry.insert(0, "1.0"); self.motor4_step_entry.pack(side="right")
        for label, direction in ((">", 1), ("<", -1)):
            button = ttk.Button(step_row, text=label, width=3, command=lambda d=direction: self.step_motor4(d))
            button.pack(side="right", padx=(2, 0) if direction > 0 else (0, 0))
            self.step_buttons[4].append(button)
        self.motor4_move = ttk.Button(frame, text="Move Motor 4", command=self.move_motor4)
        self.motor4_move.pack(fill="x", pady=(12, 6))
        self.motor4_home = ttk.Button(frame, text="Return to 0 mm", command=self.home_motor4)
        self.motor4_home.pack(fill="x")

    def _build_motor6(self, parent: ttk.Frame) -> None:
        frame = ttk.LabelFrame(parent, text="Motor 6 — Conveyor", padding=12)
        frame.grid(row=2, column=2, sticky="nsew", padx=4, pady=4)
        ttk.Label(frame, text=f"Operating belt-speed cap: {MOTOR6_GUI_MAX_MM_S:.1f} mm/s ({MOTOR6_GUI_MAX_RPM:.0f} rpm)").pack(anchor="w")
        ttk.Label(frame, text="Indexed steps from a fixed reference · first step captures start").pack(anchor="w")
        ttk.Label(frame, text="+ direction: verified forward · use controlled stop").pack(anchor="w")
        self.motor6_feedback = tk.StringVar(value="Feedback: —")
        ttk.Label(frame, textvariable=self.motor6_feedback, style="Status.TLabel").pack(
            anchor="w", pady=(10, 12)
        )
        row = ttk.Frame(frame)
        row.pack(fill="x")
        ttk.Label(row, text="Belt speed (mm/s)").pack(side="left")
        self.motor6_entry = ttk.Entry(row, width=12)
        self.motor6_entry.insert(0, f"{MOTOR6_DEFAULT_INDEX_SPEED_MM_S:.3f}")
        self.motor6_entry.pack(side="right")
        distance_row = ttk.Frame(frame)
        distance_row.pack(fill="x", pady=(4, 0))
        self.motor6_pitch_text = tk.StringVar(value=f"{NOMINAL_PITCH_MM:.3f} mm per step")
        ttk.Label(distance_row, textvariable=self.motor6_pitch_text).pack(side="left")
        self.motor6_index_feedback = tk.StringVar(value="Waiting for conveyor index backend")
        ttk.Label(frame, textvariable=self.motor6_index_feedback, wraplength=360).pack(fill="x", pady=4)
        profile = ttk.Frame(frame)
        profile.pack(fill="x", pady=(4, 0))
        ttk.Label(profile, text="Acc / dec (rpm/s)").pack(side="left")
        self.motor6_accel_entry = ttk.Entry(profile, width=7)
        self.motor6_accel_entry.insert(0, f"{MOTOR6_ACCELERATION_RPM_S:.1f}")
        self.motor6_accel_entry.pack(side="right", padx=(3, 0))
        self.motor6_decel_entry = ttk.Entry(profile, width=7)
        self.motor6_decel_entry.insert(0, f"{MOTOR6_ACCELERATION_RPM_S:.1f}")
        self.motor6_decel_entry.pack(side="right")
        step_row = ttk.Frame(frame)
        step_row.pack(fill="x", pady=(8, 0))
        ttk.Label(step_row, text="Move one step").pack(side="left")
        for label, direction in ((">", 1), ("<", -1)):
            button = ttk.Button(
                step_row, text=label, width=3,
                command=lambda d=direction: self.step_motor6(d),
            )
            button.pack(side="right", padx=(2, 0) if direction > 0 else (0, 0))
            self.step_buttons[6].append(button)
        self.motor6_resume = ttk.Button(frame, text="Resume interrupted step", command=self.resume_motor6)
        self.motor6_resume.pack(fill="x", pady=4)
        jog_row = ttk.Frame(frame)
        jog_row.pack(fill="x", pady=(4, 0))
        ttk.Label(jog_row, text="CSP jog (mm)").pack(side="left")
        self.motor6_jog_entry = ttk.Entry(jog_row, width=10)
        self.motor6_jog_entry.insert(0, "35.995")
        self.motor6_jog_entry.pack(side="right")
        jog_buttons = ttk.Frame(frame)
        jog_buttons.pack(fill="x", pady=(2, 4))
        ttk.Button(jog_buttons, text="Jog +", command=lambda: self.jog_motor6(1)).pack(side="left", expand=True, fill="x", padx=(0, 2))
        ttk.Button(jog_buttons, text="Jog −", command=lambda: self.jog_motor6(-1)).pack(side="right", expand=True, fill="x", padx=(2, 0))
        self.motor6_reference = ttk.Button(frame, text="Reset step reference here", command=self.reset_motor6_reference)
        self.motor6_reference.pack(fill="x", pady=4)
        self.motor6_direction = tk.IntVar(value=1)
        directions = ttk.Frame(frame)
        directions.pack(fill="x", pady=(8, 4))
        ttk.Radiobutton(
            directions, text="Forward (+)", variable=self.motor6_direction, value=1
        ).pack(side="left")
        ttk.Radiobutton(
            directions, text="Reverse (−)", variable=self.motor6_direction, value=-1
        ).pack(side="right")
        self.motor6_start = ttk.Button(frame, text="Manual run (disabled in CSP)", command=self.start_motor6)
        self.motor6_start.pack(fill="x", pady=(8, 6))
        self.motor6_stop = ttk.Button(
            frame, text="Stop conveyor", command=self.stop_motor6
        )
        self.motor6_stop.pack(fill="x")

    def _build_motor5(self, parent: ttk.Frame) -> None:
        frame = ttk.LabelFrame(parent, text="Motor 5 — Peeler index", padding=12)
        frame.grid(row=2, column=1, sticky="nsew", padx=4, pady=4)
        ttk.Label(frame, text="Guarded range after zero: adjustable CCW minimum to +45° CW").pack(anchor="w")
        limit_row = ttk.Frame(frame)
        limit_row.pack(fill="x", pady=(4, 0))
        ttk.Label(limit_row, text="Min CCW (deg)").pack(side="left")
        self.motor5_min_entry = ttk.Entry(limit_row, width=10)
        self.motor5_min_entry.insert(0, f"{MOTOR5_DEFAULT_MIN_ANGLE_DEG:g}")
        self.motor5_min_entry.pack(side="left", padx=6)
        self.motor5_limit_apply = ttk.Button(limit_row, text="Apply limit", command=self.apply_motor5_limit)
        self.motor5_limit_apply.pack(side="left")
        self.motor5_limit_status = tk.StringVar(value=f"Applied: {MOTOR5_DEFAULT_MIN_ANGLE_DEG:g}° default")
        ttk.Label(frame, textvariable=self.motor5_limit_status).pack(anchor="w")
        ttk.Label(frame, text=f"Step size: 0.0018° hardware count · max speed {MOTOR5_VELOCITY_RPM:.0f} rpm").pack(anchor="w")
        speed_row = ttk.Frame(frame)
        speed_row.pack(fill="x", pady=(4, 0))
        ttk.Label(speed_row, text="Manual speed (rpm)").pack(side="left")
        self.motor5_speed_entry = ttk.Entry(speed_row, width=10)
        self.motor5_speed_entry.insert(0, f"{MOTOR5_MANUAL_DEFAULT_RPM:g}")
        self.motor5_speed_entry.pack(side="right")
        self.motor5_speed_apply = ttk.Button(frame, text="Apply manual speed",
                                              command=self.apply_motor5_manual_speed)
        self.motor5_speed_apply.pack(fill="x", pady=(2, 4))
        ttk.Label(frame, text="Jog manually with < / >, stop, then set current position as zero").pack(anchor="w")
        self.motor5_feedback = tk.StringVar(value="Feedback: —")
        ttk.Label(frame, textvariable=self.motor5_feedback, style="Status.TLabel").pack(
            anchor="w", pady=(10, 8)
        )
        self.motor5_range_text = tk.StringVar(value="−180° from zero     0°     +45° from zero")
        ttk.Label(frame, textvariable=self.motor5_range_text).pack(anchor="w")
        self.motor5_angle_bar = ttk.Progressbar(
            frame, maximum=MOTOR5_MAX_ANGLE_DEG - MOTOR5_DEFAULT_MIN_ANGLE_DEG,
            mode="determinate")
        self.motor5_angle_bar.pack(fill="x", pady=(0, 8))
        self.motor5_set_zero = ttk.Button(
            frame, text="Set current position as zero", command=self.set_motor5_zero
        )
        self.motor5_set_zero.pack(fill="x", pady=(0, 8))
        row = ttk.Frame(frame)
        row.pack(fill="x")
        ttk.Label(row, text="Signed angle (deg, +CW / −CCW)").pack(side="left")
        self.motor5_entry = ttk.Entry(row, width=10)
        self.motor5_entry.insert(0, "0.0")
        self.motor5_entry.pack(side="right")
        step_row = ttk.Frame(frame); step_row.pack(fill="x", pady=(4, 0))
        ttk.Label(step_row, text="Step (deg)").pack(side="left")
        self.motor5_step_entry = ttk.Entry(step_row, width=10); self.motor5_step_entry.insert(0, "90.0"); self.motor5_step_entry.pack(side="right")
        for label, direction in ((">", -1), ("<", 1)):
            button = ttk.Button(step_row, text=label, width=3, command=lambda d=direction: self.step_motor5(d))
            button.pack(side="right", padx=(2, 0) if direction > 0 else (0, 0))
            self.step_buttons[5].append(button)
        self.motor5_move = ttk.Button(frame, text="Move Motor 5", command=self.move_motor5)
        self.motor5_move.pack(fill="x", pady=(8, 6))
        self.motor5_home = ttk.Button(
            frame, text="Return to origin", command=self.home_motor5
        )
        self.motor5_home.pack(fill="x")

    def _build_motor3(self, parent: ttk.Frame) -> None:
        frame = ttk.LabelFrame(parent, text="Motor 3 — Peeling depth · slave 0 / Axis 3", padding=12)
        frame.grid(row=0, column=1, sticky="nsew", padx=4, pady=4)
        ttk.Label(frame, text=f"Limits: 0–{MOTOR3_MAX_MM:g} mm absolute").pack(anchor="w")
        ttk.Label(frame, text="Step size: 0.0001 mm hardware count · default 1 mm").pack(anchor="w")
        ttk.Label(frame, text="Speed range: 0.1–40 mm/s · accel/decel 200 mm/s²").pack(anchor="w")
        speed_row = ttk.Frame(frame); speed_row.pack(fill="x", pady=(4, 0))
        ttk.Label(speed_row, text="Speed (mm/s)").pack(side="left")
        self.motor3_speed_entry = ttk.Entry(speed_row, width=10)
        self.motor3_speed_entry.insert(0, "40.0")
        self.motor3_speed_entry.pack(side="right")
        self.motor3_speed_apply = ttk.Button(frame, text="Apply Motor 3 speed",
                                              command=lambda: self.apply_slide_speed(3))
        self.motor3_speed_apply.pack(fill="x", pady=(2, 4))
        ttk.Label(frame, text="Move only after confirming the mechanism is clear").pack(anchor="w")
        self.motor3_feedback = tk.StringVar(value="Feedback: —")
        ttk.Label(frame, textvariable=self.motor3_feedback, style="Status.TLabel").pack(
            anchor="w", pady=(10, 12)
        )
        self.motor3_travel = ttk.Progressbar(frame, maximum=MOTOR3_MAX_MM, mode="determinate")
        self.motor3_travel.pack(fill="x", pady=(0, 8))
        row = ttk.Frame(frame)
        row.pack(fill="x")
        ttk.Label(row, text="Target (mm)").pack(side="left")
        self.motor3_entry = ttk.Entry(row, width=12)
        self.motor3_entry.insert(0, "0.500")
        self.motor3_entry.pack(side="right")
        step_row = ttk.Frame(frame); step_row.pack(fill="x", pady=(4, 0))
        ttk.Label(step_row, text="Step (mm)").pack(side="left")
        self.motor3_step_entry = ttk.Entry(step_row, width=12); self.motor3_step_entry.insert(0, "1.0"); self.motor3_step_entry.pack(side="right")
        for label, direction in ((">", 1), ("<", -1)):
            button = ttk.Button(step_row, text=label, width=3, command=lambda d=direction: self.step_motor3(d))
            button.pack(side="right", padx=(2, 0) if direction > 0 else (0, 0))
            self.step_buttons[3].append(button)
        self.motor3_move = ttk.Button(frame, text="Move Motor 3", command=self.move_motor3)
        self.motor3_move.pack(fill="x", pady=(12, 6))
        self.motor3_home = ttk.Button(frame, text="Return to 0 mm", command=self.home_motor3)
        self.motor3_home.pack(fill="x")

    def _build_motion_details(self, parent: ttk.Frame) -> ttk.LabelFrame:
        frame = ttk.LabelFrame(parent, text="Configured motion limits", padding=10)
        headings = (
            "Motor",
            "Travel / angle guard",
            "Hardware speed max",
            "Operating cap (100%)",
            "Acceleration",
            "Deceleration",
        )
        rows = (
            (
                "Motor 1",
                f"{AXIS1_MIN_MM:.3f}–{AXIS1_DEFAULT_MAX_MM:.0f} mm default; editable to {AXIS1_MAX_MM:.0f}",
                "600 mm/s",
                f"{AXIS1_VELOCITY_MM_S:.0f} mm/s",
                f"{AXIS1_ACCELERATION_MM_S2:.0f} mm/s²",
                f"{AXIS1_ACCELERATION_MM_S2:.0f} mm/s²",
            ),
            (
                "Motor 2",
                "Rotary",
                "416 rpm",
                f"{AXIS2_GUI_MAX_RPM:.1f} rpm max",
                f"{AXIS2_ACCELERATION_RPM_S:.0f} rpm/s",
                f"{AXIS2_ACCELERATION_RPM_S:.0f} rpm/s",
            ),
            (
                "Motor 3",
                f"{MOTOR3_MIN_MM:.0f}–{MOTOR3_MAX_MM:.0f} mm",
                "40 mm/s",
                f"{MOTOR3_4_VELOCITY_MM_S:.0f} mm/s",
                f"{MOTOR3_ACCELERATION_MM_S2:.0f} mm/s²",
                f"{MOTOR3_ACCELERATION_MM_S2:.0f} mm/s²",
            ),
            (
                "Motor 4",
                f"{MOTOR4_MIN_MM:.0f}–{MOTOR4_MAX_MM:.0f} mm",
                "40 mm/s",
                f"{MOTOR3_4_VELOCITY_MM_S:.0f} mm/s",
                f"{MOTOR4_ACCELERATION_MM_S2:.0f} mm/s²",
                f"{MOTOR4_ACCELERATION_MM_S2:.0f} mm/s²",
            ),
            (
                "Motor 6",
                "Conveyor rotation",
                "60 rpm",
                f"{MOTOR6_GUI_MAX_RPM:.0f} rpm",
                f"{MOTOR6_ACCELERATION_RPM_S * math.pi * MOTOR6_PULLEY_DIAMETER_MM / 60.0:.2f} mm/s²",
                f"{MOTOR6_ACCELERATION_RPM_S * math.pi * MOTOR6_PULLEY_DIAMETER_MM / 60.0:.2f} mm/s²",
            ),
            (
                "Motor 5",
                f"{MOTOR5_DEFAULT_MIN_ANGLE_DEG:g}°–+{MOTOR5_MAX_ANGLE_DEG:.0f}° default",
                "150 rpm",
                f"{MOTOR5_VELOCITY_RPM:.0f} rpm",
                f"{MOTOR5_ACCELERATION_RPM_S:.0f} rpm/s",
                f"{MOTOR5_ACCELERATION_RPM_S:.0f} rpm/s",
            ),
            (
                "Motor 7",
                "0–400 mm absolute",
                "600 mm/s catalog",
                "450 mm/s default; 600 mm/s cap",
                "225 mm/s² ramp",
                "225 mm/s² ramp",
            ),
        )
        for column, heading in enumerate(headings):
            frame.columnconfigure(column, weight=1)
            ttk.Label(frame, text=heading, style="Status.TLabel").grid(
                row=0, column=column, sticky="w", padx=(0, 18), pady=(0, 5)
            )
        for row_index, row in enumerate(rows, start=1):
            for column, value in enumerate(row):
                ttk.Label(frame, text=value).grid(
                    row=row_index, column=column, sticky="w", padx=(0, 18), pady=2
                )
        ttk.Label(
            frame,
            text=(
                "Motor 1 ramps to/from its operating cap in 2 s; Motors 3/4 use 0.2 s ramps. "
                "Motor 3/4 use 200 mm/s², their published acceleration maximum; other values are software ramps, "
                "not manufacturer acceleration ratings. Short moves may brake before reaching the cap. "
                "Within Motor 1's 400 mm stroke, a rest-to-rest move cannot reach 600 mm/s and also stop."
            ),
        ).grid(row=len(rows) + 1, column=0, columnspan=6, sticky="w", pady=(7, 0))
        ttk.Label(
            frame,
            text=(
                "Manufacturer maxima: Motor 1 600 mm/s; Motors 3/4 40 mm/s; "
                "Motors 2/5/6 416/150/60 rpm. GUI/guard speed caps match these catalog maxima. "
                "Linear Motors 3/4 use 30 mm project travel guards (30 mm catalog stroke). "
                f"Motor 6 calibrated belt speed at 60 output rpm is {MOTOR6_GUI_MAX_MM_S:.1f} mm/s. "
                "Motor 1's 225 mm/s² and rotary acceleration/deceleration settings are software profiles "
                "(rotary product pages do not specify max acceleration); validate the loaded machine. "
                "Motor 5 has no intrinsic angular stop."
            ),
            wraplength=1200,
            justify="left",
        ).grid(row=len(rows) + 2, column=0, columnspan=6, sticky="w", pady=(7, 0))
        return frame

    def toggle_motion_details(self) -> None:
        self.details_visible = not self.details_visible
        if self.details_visible:
            # The details frame and button share manual_tab; the status label
            # belongs to outer, so it cannot be used as pack's before sibling.
            self.details_frame.pack(fill="x", pady=(6, 0))
            self.details_button.configure(text="Hide hardware & motion details ▴")
        else:
            self.details_frame.pack_forget()
            self.details_button.configure(text="Show hardware & motion details ▾")

    def step_target(self, motor, entry, step_entry, direction, minimum, maximum, callback) -> None:
        try:
            position_m = {1: self.node.axis1_position_m,
                          3: self.node.motor3_position_m,
                          4: self.node.motor4_position_m}[motor]
            if (position_m is None or not math.isfinite(position_m)
                    or not self.node.feedback_is_fresh_for(f"motor{motor}")):
                raise ValueError(f"Motor {motor} step requires fresh position feedback")
            step_mm = float(step_entry.get())
            if not math.isfinite(step_mm) or step_mm <= 0.0 or direction not in (-1, 1):
                raise ValueError("Enter a finite positive step size")
            value = position_m * 1000.0 + direction * step_mm
        except ValueError as error:
            messagebox.showerror("Invalid step", str(error))
            return
        value = max(minimum, min(maximum, value))
        entry.delete(0, tk.END)
        entry.insert(0, f"{value:.4f}")
        callback()

    def step_axis1(self, direction):
        self.step_target(1, self.axis1_entry, self.axis1_step_entry, direction,
                         AXIS1_MIN_MM, self._motor1_max_mm(), self.move_axis1)

    def step_motor3(self, direction):
        self.step_target(3, self.motor3_entry, self.motor3_step_entry, direction, MOTOR3_MIN_MM, MOTOR3_MAX_MM, self.move_motor3)

    def step_motor4(self, direction):
        self.step_target(4, self.motor4_entry, self.motor4_step_entry, direction, MOTOR4_MIN_MM, MOTOR4_MAX_MM, self.move_motor4)

    def step_motor7(self, direction):
        if (self.node.motor7_position_m is None
                or not self.node.feedback_is_fresh_for("motor7")):
            messagebox.showerror("Motor 7 step", "Wait for live Motor 7 feedback.")
            return
        try:
            step_mm = float(self.motor7_step_entry.get())
            if not math.isfinite(step_mm) or step_mm <= 0 or direction not in (-1, 1):
                raise ValueError("Enter a finite positive Motor 7 step size")
            current_mm = self.node.motor7_position_m * 1000.0
            limit_mm = self._motor7_max_mm()
            target_mm = max(0.0, min(limit_mm, current_mm + direction * step_mm))
        except ValueError as error:
            messagebox.showerror("Motor 7 step", str(error))
            return
        self.motor7_entry.delete(0, tk.END)
        self.motor7_entry.insert(0, f"{target_mm:.3f}")
        self.move_motor7()

    def step_motor3_and_motor4(self, direction):
        try:
            current3_m = self.node.motor3_position_m
            current4_m = self.node.motor4_position_m
            if (current3_m is None or current4_m is None
                    or not all(math.isfinite(value) for value in (current3_m, current4_m))
                    or not self.node.feedback_is_fresh_for("motor3")
                    or not self.node.feedback_is_fresh_for("motor4")):
                raise ValueError("Motor 3/4 step requires fresh position feedback")
            current3 = current3_m * 1000.0
            current4 = current4_m * 1000.0
            step3 = float(self.motor3_step_entry.get())
            step4 = float(self.motor4_step_entry.get())
            if not all(math.isfinite(value) for value in (current3, current4, step3, step4)):
                raise ValueError("Enter finite Motor 3/4 targets and steps.")
            if step3 <= 0 or step4 <= 0:
                raise ValueError("Both Motor 3/4 step sizes must be greater than zero.")
            target3 = aligned_motor3_position_mm(
                max(MOTOR3_MIN_MM, min(MOTOR3_MAX_MM, current3 + direction * step3)))
            target4 = aligned_motor4_position_mm(
                max(MOTOR4_MIN_MM, min(MOTOR4_MAX_MM, current4 + direction * step4)))
        except ValueError as error:
            messagebox.showerror("Invalid Motor 3/4 step", str(error))
            return
        if (self.node.motor3_publisher.get_subscription_count() == 0 or
                self.node.motor4_publisher.get_subscription_count() == 0):
            messagebox.showerror("Motors 3/4 unavailable", "Both guarded backends must be running.")
            return
        if not self.apply_slide_speed(3) or not self.apply_slide_speed(4):
            return
        self.motor3_entry.delete(0, tk.END)
        self.motor3_entry.insert(0, f"{target3:.4f}")
        self.motor4_entry.delete(0, tk.END)
        self.motor4_entry.insert(0, f"{target4:.4f}")
        self.node.publish_motor3(target3)
        self.node.publish_motor4(target4)
        self.status_text.set(
            f"Motor 3/4 step commands sent: {target3:.4f} / {target4:.4f} mm"
            " · monitor feedback for completion")

    def step_motor5(self, direction):
        if (self.node.motor5_position_rad is None
                or not math.isfinite(self.node.motor5_position_rad)
                or not self.node.feedback_is_fresh_for("motor5")):
            messagebox.showerror("Motor 5 step", "Motor 5 step requires fresh position feedback.")
            return
        if self.motor5_origin_rad is None:
            if not self.apply_motor5_manual_speed():
                return
            try:
                step_deg = abs(float(self.motor5_step_entry.get()))
                if not math.isfinite(step_deg) or step_deg <= 0.0 or step_deg > MOTOR5_HARD_ANGLE_DEG:
                    raise ValueError
            except ValueError:
                messagebox.showerror("Invalid Motor 5 step", "Enter a step greater than 0 and at most 180 degrees.")
                return
            self.node.publish_motor5_manual_step(direction * step_deg)
            self.status_text.set(
                f"Motor 5 manual jog sent: {direction * step_deg:+.1f}° · stop before setting zero"
            )
            return
        try:
            measured_angle_deg = math.degrees(
                self.node.motor5_position_rad - self.motor5_origin_rad)
            target = stepped_motor5_target(
                measured_angle_deg, float(self.motor5_step_entry.get()),
                direction, MOTOR5_HARD_ANGLE_DEG,
            )
        except ValueError as error:
            messagebox.showerror("Invalid Motor 5 step", str(error))
            return
        target = max(self._motor5_min_deg(), min(MOTOR5_MAX_ANGLE_DEG, target))
        self.motor5_entry.delete(0, tk.END)
        self.motor5_entry.insert(0, f"{target:.4f}")
        self.move_motor5()

    def move_axis1(self) -> None:
        if self.node.motor1_publisher.get_subscription_count() == 0:
            messagebox.showerror("Motor 1 unavailable", "Axis 1 guarded backend is not running.")
            return
        try:
            requested_mm = float(self.axis1_entry.get())
            position_m = aligned_axis1_position_m(requested_mm, self._motor1_max_mm())
        except ValueError as error:
            messagebox.showerror("Invalid Motor 1 command", str(error))
            return
        self.node.publish_axis1(position_m)
        self.status_text.set(f"Motor 1 command sent: {position_m * 1000:.4f} mm · monitor feedback for completion")

    def apply_motor1_limit(self) -> None:
        if self.operation_auto_running or self.operation_process is not None:
            messagebox.showerror("Motor 1 limit", "Wait for the active sequence step to finish.")
            return
        if self.node.motor1_max_limit_publisher.get_subscription_count() == 0:
            messagebox.showerror("Motor 1 limit", "Motor 1 guard is not connected.")
            return
        try:
            value = float(self.axis1_max_entry.get())
            if not math.isfinite(value) or not 0.0 < value <= AXIS1_MAX_MM:
                raise ValueError("Motor 1 maximum must be greater than 0 and at most 400 mm")
        except ValueError as error:
            messagebox.showerror("Motor 1 limit", str(error))
            return
        self.node.publish_motor1_max_limit(value)
        self.status_text.set(f"Motor 1 {value:g} mm maximum requested; wait for Applied value to update.")

    def apply_motor1_speed(self) -> None:
        if self.operation_auto_running or self.operation_process is not None:
            messagebox.showerror("Motor 1 speed", "Wait for the active sequence step to finish.")
            return
        if self.node.motor1_speed_publisher.get_subscription_count() == 0:
            messagebox.showerror("Motor 1 speed", "Motor 1 guard is not connected.")
            return
        try:
            value = float(self.axis1_speed_entry.get())
            if not math.isfinite(value) or not 0.0 < value <= 600.0:
                raise ValueError("Motor 1 speed must be greater than 0 and at most 600 mm/s")
        except ValueError as error:
            messagebox.showerror("Motor 1 speed", str(error))
            return
        self.node.publish_motor1_speed(value)
        self.status_text.set(f"Motor 1 {value:g} mm/s speed cap requested; wait for Applied value to update.")

    def park_axis1(self) -> None:
        self.axis1_entry.delete(0, tk.END)
        self.axis1_entry.insert(0, f"{AXIS1_PARK_MM:.4f}")
        self.move_axis1()

    def start_axis2(self) -> None:
        if self.operation_auto_running or self.operation_motor2_started:
            self.status_text.set("Stop the active operation before using manual Motor 2 start.")
            return
        if self.node.motor2_publisher.get_subscription_count() == 0:
            messagebox.showerror("Motor 2 unavailable", "Axis 2 guarded backend is not running.")
            return
        try:
            rpm = checked_axis2_rpm(float(self.axis2_entry.get()))
            acceleration, deceleration = checked_rotary_ramp(
                float(self.axis2_accel_entry.get()),
                float(self.axis2_decel_entry.get()),
                AXIS2_ACCELERATION_RPM_S,
                rpm,
            )
        except ValueError as error:
            messagebox.showerror("Invalid Motor 2 command", str(error))
            return
        self.axis2_command_rpm = rpm * self.axis2_direction.get()
        self.axis2_running = rpm > 0.0
        self.node.publish_axis2_profile(self.axis2_command_rpm, acceleration, deceleration)
        self.status_text.set(
            f"Motor 2 speed command sent: {self.axis2_command_rpm:.1f} rpm · "
            f"acc {acceleration:.1f} / dec {deceleration:.1f} rpm/s"
        )

    def stop_axis2(self) -> None:
        if self.operation_auto_running and self.operation_motor2_started:
            self._stop_full_sequence("Motor 2 stopped by operator")
        else:
            self._stop_operation_motor2()
            self.axis2_running = False
            self.axis2_command_rpm = 0.0
            self.node.publish_axis2(0.0)
        self.status_text.set("Motor 2 stop requested; guarded deceleration is active.")

    def apply_slide_speed(self, motor: int) -> bool:
        if self.operation_auto_running or self.operation_process is not None:
            messagebox.showerror(f"Motor {motor} speed", "Wait for the active sequence step to finish.")
            return False
        publisher = {3: self.node.motor3_speed_publisher,
                     4: self.node.motor4_speed_publisher}[motor]
        if publisher.get_subscription_count() == 0:
            messagebox.showerror(f"Motor {motor} speed", f"Motor {motor} guard is not connected.")
            return False
        try:
            entry = {3: self.motor3_speed_entry, 4: self.motor4_speed_entry}[motor]
            speed = float(entry.get())
            if not math.isfinite(speed) or not MOTOR3_4_MIN_VELOCITY_MM_S <= speed <= MOTOR3_4_VELOCITY_MM_S:
                raise ValueError("Slide speed must be within 0.1..40 mm/s")
        except ValueError as error:
            messagebox.showerror(f"Motor {motor} speed", str(error))
            return False
        self.node.publish_slide_speed(motor, speed)
        self.status_text.set(f"Motor {motor} speed cap requested: {speed:g} mm/s")
        return True

    def move_motor3(self) -> None:
        if self.node.motor3_publisher.get_subscription_count() == 0:
            messagebox.showerror("Motor 3 unavailable", "Motor 3 guarded backend is not running.")
            return
        try:
            target_mm = aligned_motor3_position_mm(float(self.motor3_entry.get()))
        except ValueError as error:
            messagebox.showerror("Invalid Motor 3 command", str(error))
            return
        if not self.apply_slide_speed(3):
            return
        self.node.publish_motor3(target_mm)
        self.status_text.set(f"Motor 3 command sent: {target_mm:.3f} mm · monitor feedback for completion")

    def move_motor3_and_motor4(self) -> None:
        if (self.node.motor3_publisher.get_subscription_count() == 0 or
                self.node.motor4_publisher.get_subscription_count() == 0):
            messagebox.showerror("Motors 3/4 unavailable",
                                 "Both guarded backends must be running.")
            return
        try:
            motor3_mm = aligned_motor3_position_mm(float(self.motor3_entry.get()))
            motor4_mm = aligned_motor4_position_mm(float(self.motor4_entry.get()))
        except ValueError as error:
            messagebox.showerror("Invalid Motor 3/4 command", str(error))
            return
        if not self.apply_slide_speed(3) or not self.apply_slide_speed(4):
            return
        self.node.publish_motor3(motor3_mm)
        self.node.publish_motor4(motor4_mm)
        self.status_text.set(
            f"Motor 3/4 commands sent: {motor3_mm:.3f} / {motor4_mm:.3f} mm"
            " · monitor feedback for completion"
        )

    def home_motor3(self) -> None:
        self.motor3_entry.delete(0, tk.END)
        self.motor3_entry.insert(0, "0.000")
        self.move_motor3()

    def move_motor4(self) -> None:
        if self.node.motor4_publisher.get_subscription_count() == 0:
            messagebox.showerror("Motor 4 unavailable", "Motor 4 guarded backend is not running.")
            return
        try:
            target_mm = aligned_motor4_position_mm(float(self.motor4_entry.get()))
        except ValueError as error:
            messagebox.showerror("Invalid Motor 4 command", str(error))
            return
        if not self.apply_slide_speed(4):
            return
        self.node.publish_motor4(target_mm)
        self.status_text.set(f"Motor 4 command sent: {target_mm:.3f} mm · monitor feedback for completion")

    def home_motor4(self) -> None:
        self.motor4_entry.delete(0, tk.END)
        self.motor4_entry.insert(0, "0.000")
        self.move_motor4()

    def move_motor7(self) -> None:
        if self.operation_auto_running or self.operation_process is not None:
            messagebox.showerror("Motor 7", "Wait for the active operation sequence to finish.")
            return
        if self.node.motor7_publisher.get_subscription_count() == 0:
            messagebox.showerror("Motor 7 unavailable", "Motor 7 guarded backend is not running.")
            return
        if (self.node.motor7_position_m is None
                or not self.node.feedback_is_fresh_for("motor7")):
            messagebox.showerror("Motor 7 unavailable", "Wait for live Motor 7 feedback.")
            return
        try:
            target_mm = float(self.motor7_entry.get())
            limit_mm = self._motor7_max_mm()
            if (not math.isfinite(target_mm)
                    or not 0.0 <= target_mm <= limit_mm):
                raise ValueError(f"Motor 7 target must be 0..{limit_mm:g} mm absolute")
            if abs(target_mm - round(target_mm, 3)) > 1e-9:
                raise ValueError("Motor 7 target must use 0.001 mm increments")
        except ValueError as error:
            messagebox.showerror("Invalid Motor 7 target", str(error))
            return
        self.node.publish_motor7(target_mm)
        self.status_text.set(f"Motor 7 absolute target {target_mm:.3f} mm sent")

    def _motor7_max_mm(self) -> float:
        return self.node.motor7_max_travel_mm if self.node.motor7_max_travel_mm is not None else MOTOR7_MAX_POSITION_MM

    def apply_motor7_limit(self) -> None:
        if self.operation_auto_running or self.operation_process is not None:
            messagebox.showerror("Motor 7 limit", "Wait for the active sequence step to finish.")
            return
        if self.node.motor7_limit_publisher.get_subscription_count() == 0:
            messagebox.showerror("Motor 7 limit", "Motor 7 guard is not connected.")
            return
        try:
            value = float(self.motor7_max_entry.get())
            if not math.isfinite(value) or not 0.0 < value <= MOTOR7_MAX_POSITION_MM:
                raise ValueError("Motor 7 maximum must be greater than 0 and at most 400 mm")
        except ValueError as error:
            messagebox.showerror("Motor 7 limit", str(error))
            return
        self.node.publish_motor7_limit(value)
        self.status_text.set(f"Motor 7 0–{value:g} mm limit requested; wait for Applied value.")

    def apply_motor7_speed(self) -> None:
        if self.operation_auto_running or self.operation_process is not None:
            messagebox.showerror("Motor 7 speed", "Wait for the active sequence step to finish.")
            return
        if self.node.motor7_speed_publisher.get_subscription_count() == 0:
            messagebox.showerror("Motor 7 speed", "Motor 7 guard is not connected.")
            return
        try:
            value = float(self.motor7_speed_entry.get())
            if not math.isfinite(value) or not 0.1 <= value <= MOTOR7_MAX_SPEED_MM_S:
                raise ValueError("Motor 7 speed must be 0.1..600 mm/s")
        except ValueError as error:
            messagebox.showerror("Motor 7 speed", str(error))
            return
        self.node.publish_motor7_speed(value)
        self.status_text.set(f"Motor 7 {value:g} mm/s speed cap requested; wait for Applied value.")

    def apply_motor7_clearance(self) -> None:
        if self.operation_auto_running or self.operation_process is not None:
            messagebox.showerror("Motor 1 clearance", "Wait for the active sequence step to finish.")
            return
        if self.node.motor7_clearance_publisher.get_subscription_count() == 0:
            messagebox.showerror("Motor 1 clearance", "Motor 7 guard is not connected.")
            return
        try:
            value = float(self.motor7_clearance_entry.get())
            if not math.isfinite(value) or not 0.0 <= value <= AXIS1_MAX_MM:
                raise ValueError("Motor 1 clearance maximum must be 0..400 mm")
        except ValueError as error:
            messagebox.showerror("Motor 1 clearance", str(error))
            return
        self.node.publish_motor7_clearance(value)
        self.status_text.set(f"Motor 7 Motor 1 clearance 0–{value:g} mm requested; wait for Applied value.")

    def home_motor7(self) -> None:
        self.motor7_entry.delete(0, tk.END)
        self.motor7_entry.insert(0, "0.0")
        self.move_motor7()

    def set_motor5_zero(self) -> None:
        if self.node.motor5_zero_publisher.get_subscription_count() == 0:
            messagebox.showerror("Motor 5 unavailable", "Motor 5 guarded backend is not running.")
            return
        if self.node.motor5_position_rad is None:
            messagebox.showerror("Motor 5 unavailable", "No valid Motor 5 feedback is available.")
            return
        if not self.node.feedback_is_fresh_for("motor5"):
            messagebox.showerror("Motor 5 feedback stale", "Wait for fresh Motor 5 feedback before capturing zero.")
            return
        if not messagebox.askyesno(
            "Confirm Motor 5 stopped",
            "Confirm the mechanism is stationary and at the intended zero pose. "
            "The GUI has no independent drive-state or velocity interlock for this action.",
        ):
            return
        self.node.set_motor5_zero()
        self.status_text.set("Motor 5 zero request sent; wait for the backend zero position before moving.")

    def move_motor5(self) -> None:
        if self.node.motor5_publisher.get_subscription_count() == 0:
            messagebox.showerror("Motor 5 unavailable", "Motor 5 guarded backend is not running.")
            return
        if self.motor5_origin_rad is None:
            messagebox.showerror("Motor 5 zero required", "Set the current Motor 5 position as zero first.")
            return
        try:
            signed_angle_deg = float(self.motor5_entry.get())
            if not math.isfinite(signed_angle_deg) or not -MOTOR5_HARD_ANGLE_DEG <= signed_angle_deg <= MOTOR5_HARD_ANGLE_DEG:
                raise ValueError("Motor 5 signed angle must be -180..+180 degrees")
        except ValueError as error:
            messagebox.showerror("Invalid Motor 5 command", str(error))
            return
        if signed_angle_deg > MOTOR5_MAX_ANGLE_DEG:
            messagebox.showerror("Invalid Motor 5 command",
                                 f"Motor 5 cannot move above +{MOTOR5_MAX_ANGLE_DEG:g}° from runtime zero")
            return
        if signed_angle_deg < self._motor5_min_deg():
            messagebox.showerror("Invalid Motor 5 command",
                                 f"Motor 5 cannot move below {self._motor5_min_deg():g}° from runtime zero")
            return
        if not self.apply_motor5_manual_speed():
            return
        self.node.publish_motor5(signed_angle_deg)
        self.status_text.set(f"Motor 5 command sent: {signed_angle_deg:+.1f}° · monitor feedback for completion")

    def apply_motor5_manual_speed(self) -> bool:
        if self.operation_auto_running or self.operation_process is not None:
            messagebox.showerror("Motor 5 manual speed", "Wait for the active sequence step to finish.")
            return False
        if self.node.motor5_speed_publisher.get_subscription_count() == 0:
            messagebox.showerror("Motor 5 manual speed", "Motor 5 guard is not connected.")
            return False
        try:
            rpm = float(self.motor5_speed_entry.get())
            if not math.isfinite(rpm) or not 1.0 <= rpm <= MOTOR5_VELOCITY_RPM:
                raise ValueError("Motor 5 manual speed must be 1..150 rpm")
        except ValueError as error:
            messagebox.showerror("Motor 5 manual speed", str(error))
            return False
        self.node.publish_motor5_speed(rpm)
        self.status_text.set(f"Motor 5 manual speed requested: {rpm:g} rpm")
        return True

    def home_motor5(self) -> None:
        if self.motor5_origin_rad is None:
            messagebox.showerror("Motor 5 zero required", "Set the current Motor 5 position as zero first.")
            return
        if not self.apply_motor5_manual_speed():
            return
        self.node.publish_motor5(0.0)
        self.status_text.set("Motor 5 return-to-origin command sent; monitor feedback for completion.")

    def apply_motor5_limit(self) -> None:
        if self.operation_auto_running or self.operation_process is not None:
            messagebox.showerror("Motor 5 limit", "Wait for the active sequence step to finish.")
            return
        if self.node.motor5_min_limit_publisher.get_subscription_count() == 0:
            messagebox.showerror("Motor 5 limit", "Motor 5 guard is not connected.")
            return
        try:
            value = float(self.motor5_min_entry.get())
            if not math.isfinite(value) or not -MOTOR5_HARD_ANGLE_DEG <= value <= 0.0:
                raise ValueError("Motor 5 minimum must be between -180 and 0 degrees")
        except ValueError as error:
            messagebox.showerror("Motor 5 limit", str(error))
            return
        self.node.publish_motor5_min_limit(value)
        self.status_text.set(f"Motor 5 {value:g}° minimum requested; wait for Applied value to update.")

    def start_motor6(self) -> None:
        messagebox.showinfo(
            "Motor 6 is position controlled",
            "Use the 140 mm fixture index controls. Continuous manual speed is disabled in CSP mode.",
        )
        return
        # Kept below for reference while commissioning older CSV hardware.
        status = self.node.motor6_index_status
        if (not self.node.motor6_status_fresh() or not status.get("fresh")
                or self.motor6_pending or status.get("state") == "indexing"):
            messagebox.showerror("Motor 6 unavailable", "Wait for fresh feedback and finish or stop the index first.")
            return
        try:
            rpm = checked_motor6_speed_mm_s(float(self.motor6_entry.get()))
            acceleration, deceleration = checked_rotary_ramp(
                float(self.motor6_accel_entry.get()), float(self.motor6_decel_entry.get()),
                MOTOR6_ACCELERATION_RPM_S, rpm,
            )
        except ValueError as error:
            messagebox.showerror("Invalid Motor 6 command", str(error))
            return
        self.motor6_lease = None
        self.motor6_lease_request = None
        self.operation_conveyor_target = None
        self.motor6_command_rpm = rpm * self.motor6_direction.get()
        self.motor6_running = rpm > 0.0
        self.node.publish_motor6_profile(self.motor6_command_rpm, acceleration, deceleration)
        self.status_text.set("Motor 6 manual conveyor command sent; a new step grid starts after manual motion.")

    def stop_motor6(self) -> None:
        if self.operation_auto_running:
            self._stop_full_sequence("Conveyor stop or status loss")
        self.motor6_running = False
        self.motor6_command_rpm = 0.0
        self.motor6_pending = None
        self.motor6_lease = None
        self.motor6_lease_request = None
        self.operation_conveyor_request = None
        self.node.publish_motor6(0.0)
        self.status_text.set("Motor 6 stop requested; interrupted index is retained for Resume.")

    def _request_motor6_index(self, operation: str, **values) -> bool:
        if (self.motor6_pending or not self.node.motor6_status_fresh()
                or self.node.motor6_index_publisher.get_subscription_count() == 0):
            messagebox.showerror("Motor 6 unavailable", "Wait for the index backend and current request to finish.")
            return False
        status = self.node.motor6_index_status
        request = dict(id=uuid.uuid4().hex, session=status["session"],
                       reference_id=status["reference_id"], op=operation,
                       sent_ns=self.node.get_clock().now().nanoseconds, **values)
        self.motor6_pending = dict(request, sent=time.monotonic())
        self.motor6_lease = request["id"] if operation in ("index", "resume", "jog") else None
        self.motor6_lease_request = request if self.motor6_lease else None
        self.node.publish_motor6_index(request)
        self.status_text.set("Motor 6 index request sent; waiting for backend acceptance.")
        return True

    def step_motor6(self, direction: int, speed_mm_s: float | None = None,
                    acceleration_rpm_s: float | None = None,
                    deceleration_rpm_s: float | None = None) -> bool:
        status = self.node.motor6_index_status
        if (self.motor6_running or not status.get("stopped")
                or status.get("state") not in ("ready", "unreferenced")):
            messagebox.showerror("Motor 6 not ready", "Wait until stopped; use Resume for an interrupted step.")
            return False
        try:
            speed_rpm = checked_motor6_speed_mm_s(
                float(self.motor6_entry.get()) if speed_mm_s is None else speed_mm_s)
            if speed_rpm <= 0.0:
                raise ValueError("Step speed must be greater than zero")
            acceleration, deceleration = checked_rotary_ramp(
                float(self.motor6_accel_entry.get()) if acceleration_rpm_s is None else acceleration_rpm_s,
                float(self.motor6_decel_entry.get()) if deceleration_rpm_s is None else deceleration_rpm_s,
                MOTOR6_ACCELERATION_RPM_S, speed_rpm,
            )
        except ValueError as error:
            messagebox.showerror("Invalid Motor 6 step", str(error))
            return False
        index = status["index"] if status.get("referenced") else 0
        return self._request_motor6_index("index", index=index + direction, rpm=speed_rpm,
                                         acceleration=acceleration, deceleration=deceleration)

    def resume_motor6(self) -> None:
        try:
            speed_rpm = checked_motor6_speed_mm_s(float(self.motor6_entry.get()))
            if speed_rpm <= 0.0:
                raise ValueError("Resume speed must be greater than zero")
            acceleration, deceleration = checked_rotary_ramp(
                float(self.motor6_accel_entry.get()), float(self.motor6_decel_entry.get()),
                MOTOR6_ACCELERATION_RPM_S, speed_rpm)
        except ValueError as error:
            messagebox.showerror("Invalid Motor 6 resume profile", str(error))
            return
        self._request_motor6_index("resume", rpm=speed_rpm,
                                   acceleration=acceleration, deceleration=deceleration)

    def jog_motor6(self, direction: int) -> None:
        status = self.node.motor6_index_status
        if (self.motor6_running or not status.get("stopped")
                or status.get("state") not in ("ready", "unreferenced")):
            messagebox.showerror("Motor 6 not ready", "Jog requires fresh, stopped conveyor feedback.")
            return
        try:
            distance = abs(float(self.motor6_jog_entry.get()))
            speed = checked_motor6_speed_mm_s(float(self.motor6_entry.get()))
            acceleration, deceleration = checked_rotary_ramp(
                float(self.motor6_accel_entry.get()), float(self.motor6_decel_entry.get()),
                MOTOR6_ACCELERATION_RPM_S, speed,
            )
            if distance <= 0.0:
                raise ValueError("Jog distance must be greater than zero")
        except ValueError as error:
            messagebox.showerror("Invalid Motor 6 jog", str(error))
            return
        self._request_motor6_index(
            "jog", distance_mm=direction * distance, rpm=speed,
            acceleration=acceleration, deceleration=deceleration,
        )

    def reset_motor6_reference(self) -> None:
        if messagebox.askyesno("Reset conveyor step reference",
                               "Use this stopped position as a new step reference? This replaces the previous target grid."):
            if self._request_motor6_index("reference"):
                self.operation_conveyor_target = None

    def _update_motor6_index(self) -> None:
        status = self.node.motor6_index_status
        fresh = self.node.motor6_status_fresh()
        pending = self.motor6_pending
        if pending and fresh and status.get("request_id") == pending["id"]:
            self.motor6_pending = None
            accepted = status.get("request_ok") is True
            self.status_text.set(status.get("request_message", "Conveyor request processed"))
            if not accepted:
                self.motor6_lease = None
                self.motor6_lease_request = None
            if self.operation_conveyor_request == pending["id"]:
                self.operation_conveyor_request = None
                if accepted:
                    self.operation_conveyor_target = (status["session"], status["reference_id"], status["target_index"])
                    if self.operation_pending_advance or self.operation_step_index == 0:
                        self.operation_step_index = 1
                        self._update_operation_step_text()
                elif self.operation_auto_running:
                    self._stop_full_sequence(status.get("request_message", "Conveyor request rejected"))
                self.operation_pending_advance = False
        elif pending and time.monotonic() - pending["sent"] > 1.0:
            self.stop_motor6()
            if self.operation_auto_running:
                self._stop_full_sequence("Conveyor acknowledgement timed out")
            self.status_text.set("No conveyor acknowledgement; stop requested. Check backend status before retrying.")
        if self.motor6_lease:
            if not fresh:
                self.stop_motor6()
                self.status_text.set("Conveyor index status lost; controlled stop requested.")
            elif self.motor6_pending or status.get("state") in ("indexing", "jogging"):
                self.node.publish_motor6_index(self.motor6_lease_request)
            else:
                self.motor6_lease = None
                self.motor6_lease_request = None
        if fresh:
            error = status.get("error_mm")
            error_text = "" if error is None else f" · Error {error:+.4f} mm"
            self.motor6_index_feedback.set(status.get("message", "") + error_text)
            pitch = float(status["pitch_mm"])
            self.motor6_pitch_text.set(f"{pitch:.3f} mm per step")
            entry = self.operation_entries["Step 1 · Motor 6 positioning distance (mm)"]
            if entry.get() != f"{pitch:.3f}":
                entry.configure(state="normal")
                self._set_entry_value(entry, f"{pitch:.3f}")
                entry.configure(state="readonly")
        else:
            self.motor6_index_feedback.set("Waiting for conveyor index backend")

    def _operation_conveyor_ready(self) -> bool:
        if self.operation_step_index != 1:
            return True
        return self._operation_conveyor_target_stopped()

    def _operation_conveyor_target_stopped(self) -> bool:
        status = self.node.motor6_index_status
        return (self.node.motor6_status_fresh() and status.get("state") == "ready"
                and status.get("stopped") and self.operation_conveyor_target ==
                (status.get("session"), status.get("reference_id"), status.get("index")))

    def _poll_operation_process(self) -> None:
        process = self.operation_process
        if process is None or process.poll() is None:
            return
        output, _ = process.communicate()
        step, advance = self.operation_process_step
        self.operation_process = None
        self.operation_process_step = None
        if self.operation_contour_file:
            try:
                os.unlink(self.operation_contour_file)
            except OSError:
                pass
            self.operation_contour_file = None
        if process.returncode == 0:
            if step == 7:
                self._stop_operation_motor2()
            if advance or step >= self.operation_step_index:
                self.operation_step_index = step + 1
                self._update_operation_step_text()
            self.status_text.set(f"Completed {self.operation_steps[step]} (feedback confirmed).")
        else:
            self._stop_operation_motor2()
            lines = [line.strip() for line in output.splitlines() if line.strip()]
            stop_lines = [line for line in lines if line.startswith("Step 3 stopped:")]
            detail = (stop_lines[-1] if stop_lines else lines[-1] if lines
                      else f"Child command exited with status {process.returncode}")
            self.status_text.set(f"Operation stopped: {detail}")
            if self.operation_auto_running:
                self._stop_full_sequence(detail)
            messagebox.showerror("Operation stopped", detail)

    def stop_rotary_motors(self) -> None:
        self.operation_auto_running = False
        self.operation_motor2_started = False
        self.operation_motor2_started_at = None
        if self.operation_process is not None and self.operation_process.poll() is None:
            self.operation_process.send_signal(signal.SIGINT)
        self.axis2_running = False
        self.axis2_command_rpm = 0.0
        self.motor6_running = False
        self.motor6_command_rpm = 0.0
        self.motor6_lease = None
        self.motor6_lease_request = None
        self.motor6_pending = None
        self.operation_conveyor_request = None
        for _ in range(5):
            self.node.publish_axis2(0.0)
            self.node.publish_motor6(0.0)
        self.status_text.set("Sequence interrupt requested; Motor 2/6 controlled stops sent. Position guards retain their last targets.")

    def tick(self) -> None:
        # Drain available subscriptions without keeping old position samples in
        # a GUI-rate queue. Motion itself runs in the independent 200 Hz guard.
        for _ in range(8):
            rclpy.spin_once(self.node, timeout_sec=0.0)
        self._poll_operation_process()
        self.motor5_origin_rad = self.node.motor5_zero_position_rad
        self._update_motor6_index()
        self._advance_full_sequence()
        backend = {
            "motor1": self.node.motor1_publisher.get_subscription_count() > 0
            or self.node.feedback_times["motor1"] is not None,
            "motor2": self.node.motor2_publisher.get_subscription_count() > 0
            or self.node.feedback_times["motor2"] is not None,
            "motor3": self.node.motor3_publisher.get_subscription_count() > 0
            or self.node.feedback_times["motor3"] is not None,
            "motor4": self.node.motor4_publisher.get_subscription_count() > 0
            or self.node.feedback_times["motor4"] is not None,
            "motor5": (
                self.node.motor5_publisher.get_subscription_count() > 0
                and self.node.motor5_zero_publisher.get_subscription_count() > 0
                and self.node.motor5_manual_step_publisher.get_subscription_count() > 0
            ) or self.node.feedback_times["motor5"] is not None,
            "motor6": self.node.motor6_publisher.get_subscription_count() > 0
            or self.node.feedback_times["motor6"] is not None,
            "motor7": self.node.motor7_publisher.get_subscription_count() > 0
            or self.node.feedback_times["motor7"] is not None,
        }
        fresh = {
            motor: self.node.feedback_is_fresh_for(motor) for motor in backend
        }
        status_ready = {
            motor: (
                self.node.drive_status[motor] is not None
                and (self.node.drive_status[motor] & OPERATION_ENABLED_MASK)
                == OPERATION_ENABLED_VALUE
            )
            for motor in backend
        }
        feedback_ready = {motor: backend[motor] and fresh[motor] for motor in backend}
        ready = {
            motor: feedback_ready[motor] and status_ready[motor] for motor in backend
        }

        if self.axis2_running and not ready["motor2"]:
            self.axis2_running = False
            self.axis2_command_rpm = 0.0
            for _ in range(5):
                self.node.publish_axis2(0.0)
            self.status_text.set("Motor 2 feedback lost; repeated controlled stop commands sent.")
            if self.operation_auto_running and self.operation_motor2_started:
                self._stop_full_sequence("Motor 2 feedback lost")
        if self.motor6_running and (not ready["motor6"] or not self.node.motor6_status_fresh()):
            self.stop_motor6()
            self.status_text.set("Motor 6 feedback lost; controlled stop requested.")

        axis1_ready = ready["motor1"]
        axis2_ready = ready["motor2"]
        motor3_ready = ready["motor3"]
        motor4_ready = ready["motor4"]
        motor5_ready = backend["motor5"] and ready["motor5"]
        motor6_ready = ready["motor6"]
        motor7_ready = ready["motor7"]
        self.axis1_move.configure(state="normal" if axis1_ready else "disabled")
        self.axis1_park.configure(state="normal" if axis1_ready else "disabled")
        self.axis1_limit_apply.configure(
            state="normal" if self.node.motor1_max_limit_publisher.get_subscription_count() > 0
            and not self.operation_auto_running and self.operation_process is None else "disabled")
        self.axis1_limit_status.set(
            f"Applied: {self._motor1_max_mm():g} mm" if self.node.motor1_max_limit_mm is not None
            else f"Default: {AXIS1_DEFAULT_MAX_MM:g} mm · awaiting guard")
        self.axis1_speed_apply.configure(
            state="normal" if self.node.motor1_speed_publisher.get_subscription_count() > 0
            and not self.operation_auto_running and self.operation_process is None else "disabled")
        self.axis1_speed_status.set(
            f"Applied: {self.node.motor1_speed_mm_s:g} mm/s"
            if self.node.motor1_speed_mm_s is not None
            else f"Default: {AXIS1_VELOCITY_MM_S:g} mm/s · awaiting guard")
        self.axis2_start.configure(
            state="normal" if axis2_ready and not self.operation_auto_running
            and not self.operation_motor2_started else "disabled")
        self.axis2_stop.configure(state="normal" if backend["motor2"] else "disabled")
        self.motor3_move.configure(state="normal" if motor3_ready else "disabled")
        self.motor3_home.configure(state="normal" if motor3_ready else "disabled")
        self.motor4_move.configure(state="normal" if motor4_ready else "disabled")
        self.motor4_home.configure(state="normal" if motor4_ready else "disabled")
        self.motor7_move.configure(state="normal" if motor7_ready and not self.operation_auto_running else "disabled")
        self.motor7_home.configure(state="normal" if motor7_ready and not self.operation_auto_running else "disabled")
        self.motor7_limit_apply.configure(
            state="normal" if self.node.motor7_limit_publisher.get_subscription_count() > 0
            and not self.operation_auto_running and self.operation_process is None else "disabled")
        self.motor7_speed_apply.configure(
            state="normal" if self.node.motor7_speed_publisher.get_subscription_count() > 0
            and not self.operation_auto_running and self.operation_process is None else "disabled")
        self.motor7_clearance_apply.configure(
            state="normal" if self.node.motor7_clearance_publisher.get_subscription_count() > 0
            and not self.operation_auto_running and self.operation_process is None else "disabled")
        self.motor7_limit_status.set(
            f"Applied: 0–{self._motor7_max_mm():g} mm" if self.node.motor7_max_travel_mm is not None
            else "Default: 0–400 mm · awaiting guard")
        self.motor7_speed_status.set(
            f"Applied: {self.node.motor7_speed_mm_s:g} mm/s" if self.node.motor7_speed_mm_s is not None
            else "Default: 450 mm/s · awaiting guard")
        self.motor7_clearance_status.set(
            f"M1 allowed: 0–{self.node.motor7_clearance_max_mm:g} mm"
            if self.node.motor7_clearance_max_mm is not None
            else "M1 must be 0–150 mm to move M7")
        self.motor3_speed_apply.configure(
            state="normal" if self.node.motor3_speed_publisher.get_subscription_count() > 0
            and not self.operation_auto_running and self.operation_process is None else "disabled")
        self.motor4_speed_apply.configure(
            state="normal" if self.node.motor4_speed_publisher.get_subscription_count() > 0
            and not self.operation_auto_running and self.operation_process is None else "disabled")
        self.motor34_move.configure(state="normal" if motor3_ready and motor4_ready else "disabled")
        for button in self.motor34_step_buttons:
            button.configure(state="normal" if motor3_ready and motor4_ready else "disabled")
        self.motor5_set_zero.configure(state="normal" if motor5_ready else "disabled")
        self.motor5_limit_apply.configure(
            state="normal" if self.node.motor5_min_limit_publisher.get_subscription_count() > 0
            and not self.operation_auto_running and self.operation_process is None else "disabled")
        self.motor5_speed_apply.configure(
            state="normal" if self.node.motor5_speed_publisher.get_subscription_count() > 0
            and not self.operation_auto_running and self.operation_process is None else "disabled")
        self.motor5_limit_status.set(
            f"Applied: {self._motor5_min_deg():g}°" if self.node.motor5_min_limit_deg is not None
            else f"Default: {MOTOR5_DEFAULT_MIN_ANGLE_DEG:g}° · awaiting guard")
        self.motor5_range_text.set(
            f"{self._motor5_min_deg():g}° from zero     0°     +{MOTOR5_MAX_ANGLE_DEG:g}° from zero")
        self.motor5_angle_bar.configure(
            maximum=MOTOR5_MAX_ANGLE_DEG - self._motor5_min_deg())
        motor5_motion_ready = motor5_ready and self.motor5_origin_rad is not None
        self.motor5_move.configure(state="normal" if motor5_motion_ready else "disabled")
        self.motor5_home.configure(state="normal" if motor5_motion_ready else "disabled")
        index_status = self.node.motor6_index_status
        index_live = self.node.motor6_status_fresh() and index_status.get("fresh", False)
        index_idle = index_live and index_status.get("stopped") and not self.motor6_pending
        index_step_ready = index_idle and index_status.get("state") in ("ready", "unreferenced")
        self.motor6_start.configure(state="normal" if motor6_ready and index_live and not self.motor6_pending and index_status.get("state") != "indexing" else "disabled")
        self.motor6_resume.configure(state="normal" if index_idle and index_status.get("state") == "interrupted" else "disabled")
        self.motor6_reference.configure(state="normal" if index_idle and index_status.get("state") not in ("indexing", "manual") else "disabled")
        self.motor6_stop.configure(state="normal" if backend["motor6"] else "disabled")
        for motor_id in (1, 3, 4):
            state = "normal" if ready[f"motor{motor_id}"] else "disabled"
            for button in self.step_buttons[motor_id]:
                button.configure(state=state)
        for button in self.step_buttons[5]:
            button.configure(state="normal" if motor5_ready else "disabled")
        for button in self.step_buttons[6]:
            button.configure(state="normal" if motor6_ready and index_step_ready and not self.motor6_running else "disabled")
        for button in self.step_buttons[7]:
            button.configure(state="normal" if motor7_ready and not self.operation_auto_running else "disabled")

        if self.axis2_running:
            self.node.publish_axis2(self.axis2_command_rpm)
        if self.motor6_running:
            self.node.publish_motor6(self.motor6_command_rpm)

        if self.node.axis1_position_m is None:
            self.axis1_feedback.set("Waiting for Motor 1 feedback")
        else:
            state = "FEEDBACK LIVE" if fresh["motor1"] else "FEEDBACK STALE"
            self.axis1_feedback.set(
                f"{state} · Actual: {self.node.axis1_position_m * 1000:.3f} mm"
            )
        if self.node.axis2_velocity_rad_s is None:
            self.axis2_feedback.set("Waiting for Motor 2 feedback")
        else:
            rpm = self.node.axis2_velocity_rad_s * 30.0 / math.pi
            state = "FEEDBACK LIVE" if fresh["motor2"] else "FEEDBACK STALE"
            self.axis2_feedback.set(f"{state} · Actual: {rpm:.2f} rpm")
        if self.node.motor4_position_m is None:
            self.motor4_feedback.set("Waiting for Motor 4 feedback")
            self.motor4_travel.configure(value=0.0)
        else:
            state = "FEEDBACK LIVE" if fresh["motor4"] else "FEEDBACK STALE"
            motor4_mm = self.node.motor4_position_m * 1000.0
            self.motor4_feedback.set(
                f"{state} · Actual: {motor4_mm:.3f} mm / {MOTOR4_MAX_MM:g} mm"
            )
            self.motor4_travel.configure(value=max(0.0, min(MOTOR4_MAX_MM, motor4_mm)))
        if self.node.motor3_position_m is None:
            self.motor3_feedback.set("Waiting for Motor 3 feedback")
            self.motor3_travel.configure(value=0.0)
        else:
            state = "FEEDBACK LIVE" if fresh["motor3"] else "FEEDBACK STALE"
            motor3_mm = self.node.motor3_position_m * 1000.0
            self.motor3_feedback.set(
                f"{state} · Actual: {motor3_mm:.3f} mm / {MOTOR3_MAX_MM:g} mm"
            )
            self.motor3_travel.configure(value=max(0.0, min(MOTOR3_MAX_MM, motor3_mm)))
        if self.node.motor6_velocity_rad_s is None:
            self.motor6_feedback.set("Waiting for Motor 6 feedback")
        else:
            rpm = self.node.motor6_velocity_rad_s * 30.0 / math.pi
            belt_speed_mm_s = rpm * math.pi * MOTOR6_PULLEY_DIAMETER_MM * TRANSMISSION_RATIO * TRAVEL_CALIBRATION / 60.0
            state = "FEEDBACK LIVE" if fresh["motor6"] else "FEEDBACK STALE"
            position_text = "Encoder travel: unavailable"
            if self.node.motor6_position_rad is not None:
                position_text = (
                    f"Encoder travel: {self.node.motor6_position_rad * MOTOR6_PULLEY_DIAMETER_MM * TRANSMISSION_RATIO * TRAVEL_CALIBRATION / 2.0:.2f} mm"
                )
            self.motor6_feedback.set(
                f"{state} · Actual speed: {belt_speed_mm_s:.2f} mm/s\n{position_text}"
            )
        if self.node.motor5_position_rad is None:
            self.motor5_feedback.set("Waiting for Motor 5 feedback")
        elif self.motor5_origin_rad is None:
            state = "FEEDBACK LIVE" if fresh["motor5"] else "FEEDBACK STALE"
            self.motor5_feedback.set(f"{state} · Set runtime zero after confirming stopped")
            self.motor5_angle_bar.configure(value=-self._motor5_min_deg())
        else:
            relative_deg = math.degrees(
                self.node.motor5_position_rad - self.motor5_origin_rad
            )
            state = "FEEDBACK LIVE" if fresh["motor5"] else "FEEDBACK STALE"
            self.motor5_feedback.set(f"{state} · Relative: {relative_deg:+.3f}°")
            self.motor5_angle_bar.configure(value=max(
                0.0, min(MOTOR5_MAX_ANGLE_DEG - self._motor5_min_deg(),
                         relative_deg - self._motor5_min_deg())))

        if self.node.motor7_position_m is None:
            self.motor7_feedback.set("Waiting for Motor 7 feedback")
        else:
            state = "FEEDBACK LIVE" if fresh["motor7"] else "FEEDBACK STALE"
            absolute_mm = self.node.motor7_position_m * 1000.0
            self.motor7_feedback.set(
                f"{state} · Encoder: {absolute_mm:.3f} mm · "
                f"range 0–{self._motor7_max_mm():g} mm"
            )

        fresh_count = sum(feedback_ready.values())
        connected_count = sum(backend.values())
        status_count = sum(status_ready.values())
        self.connection_text.set(
            f"Control paths: {connected_count}/7 · feedback: {fresh_count}/7 · drives enabled: {status_count}/7"
        )
        if (self.operation_step_index < len(self.operation_steps)
                and self._operation_step_ready(self.operation_step_index)
                and not self.operation_auto_running
                and self.operation_process is None
                and not self.motor6_pending and not self.operation_conveyor_request
                and self._operation_conveyor_ready()):
            self.operation_next_button.configure(state="normal")
        else:
            self.operation_next_button.configure(state="disabled")
        self.operation_selected_button.configure(
            state="normal" if self._operation_step_ready(self.operation_steps.index(self.operation_selected_step.get()))
            and not self.operation_auto_running and self.operation_process is None
            and not self.motor6_pending and not self.operation_conveyor_request else "disabled")
        self.operation_full_button.configure(
            state="normal" if MOTOR7_TRANSFER_READY and not self.operation_auto_running
            and self.operation_process is None and not self.motor6_pending
            and not self.operation_conveyor_request and not self.axis2_running
            and all(self._operation_step_ready(step) for step in (0, 2, 4, 5, 6, 7, 8, 9, 10)) else "disabled")
        self.operation_capture_button.configure(state="disabled" if self.operation_auto_running else "normal")
        if connected_count == 0:
            banner, color = "BACKEND OFFLINE · motor commands disabled", "#5b6470"
        elif fresh_count != connected_count:
            banner, color = "FEEDBACK MISSING OR STALE · check each motor panel", "#b54708"
        elif status_count != len(backend):
            not_ready = [str(motor) for motor in backend if not status_ready[motor]]
            banner, color = (
                f"DRIVES NOT READY · waiting for operation enabled (0x0567): Motor {', '.join(not_ready)}",
                "#b54708",
            )
        else:
            banner, color = (
                "ALL DRIVES READY · manual commands unlocked · full cycle transfer pending",
                "#175cd3",
            )
        self.machine_banner.configure(text=banner, bg=color)
        self.root.after(100, self.tick)

    def close(self) -> None:
        if self.operation_process is not None:
            self.operation_process.send_signal(signal.SIGINT)
        self.axis2_running = False
        self.motor6_running = False
        for _ in range(5):
            self.node.publish_axis2(0.0)
            self.node.publish_motor6(0.0)
        self.root.destroy()


def main() -> None:
    rclpy.init()
    node = YuzuOperatorNode()
    root = tk.Tk()
    YuzuOperatorGui(root, node)
    try:
        root.mainloop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
