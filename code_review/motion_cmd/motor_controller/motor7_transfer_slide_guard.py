"""Guarded Motor 7 manual control, positive toward the peeler."""

import math

import rclpy
from control_msgs.msg import DynamicJointState
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray


JOINT = "motor7_joint"
PUBLIC_TOPIC = "/yuzu/motor7/target_position_mm"
RAW_TOPIC = "/motor7_raw_position_controller/commands"
ZERO_TOPIC = "/yuzu/motor7/zero_position_m"
MAX_TRAVEL_MM = 400.0
DEFAULT_MOTOR1_CLEARANCE_MM = 150.0
MAX_MOTOR1_CLEARANCE_MM = 400.0
MAX_SPEED_M_S = 0.600
DEFAULT_SPEED_M_S = 0.450
MIN_SPEED_M_S = 0.0001
LIMIT_COMMAND_TOPIC = "/yuzu/motor7/set_max_travel_mm"
LIMIT_STATUS_TOPIC = "/yuzu/motor7/max_travel_mm"
SPEED_COMMAND_TOPIC = "/yuzu/motor7/set_max_velocity_mm_s"
SPEED_STATUS_TOPIC = "/yuzu/motor7/max_velocity_mm_s"
MOTOR1_CLEARANCE_COMMAND_TOPIC = "/yuzu/motor7/set_motor1_clearance_max_mm"
MOTOR1_CLEARANCE_STATUS_TOPIC = "/yuzu/motor7/motor1_clearance_max_mm"
ACCEL_M_S2 = 0.225
RATE_HZ = 200.0


class Motor7PositionGuard(Node):
    def __init__(self) -> None:
        super().__init__("motor7_transfer_slide_guard")
        self.origin = 0.0  # Drive feedback is the physical 0..400 mm coordinate.
        self.feedback = None
        self.feedback_time = None
        self.status = None
        self.status_time = None
        self.motor1_position = None
        self.motor1_feedback_time = None
        self.stable_samples = 0
        self.command = None
        self.target = None
        self.velocity = 0.0
        self.operator_command_received = False
        self.requires_motor1_clearance = False
        self.motor1_clearance_max_mm = DEFAULT_MOTOR1_CLEARANCE_MM
        self.active_limit_mm = MAX_TRAVEL_MM
        self.max_velocity_m_s = DEFAULT_SPEED_M_S
        self.raw_publisher = self.create_publisher(Float64MultiArray, RAW_TOPIC, 10)
        zero_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.zero_publisher = self.create_publisher(Float64, ZERO_TOPIC, zero_qos)
        self.limit_publisher = self.create_publisher(Float64, LIMIT_STATUS_TOPIC, zero_qos)
        self.speed_publisher = self.create_publisher(Float64, SPEED_STATUS_TOPIC, zero_qos)
        self.motor1_clearance_publisher = self.create_publisher(Float64, MOTOR1_CLEARANCE_STATUS_TOPIC, zero_qos)
        self.limit_publisher.publish(Float64(data=self.active_limit_mm))
        self.speed_publisher.publish(Float64(data=self.max_velocity_m_s * 1000.0))
        self.zero_publisher.publish(Float64(data=self.origin))
        self.motor1_clearance_publisher.publish(Float64(data=self.motor1_clearance_max_mm))
        self.create_subscription(Float64, PUBLIC_TOPIC, self.on_target, 10)
        self.create_subscription(Float64, LIMIT_COMMAND_TOPIC, self.on_limit_command, 10)
        self.create_subscription(Float64, SPEED_COMMAND_TOPIC, self.on_speed_command, 10)
        self.create_subscription(Float64, MOTOR1_CLEARANCE_COMMAND_TOPIC, self.on_motor1_clearance_command, 10)
        self.create_subscription(JointState, "/joint_states", self.on_joint_state, 10)
        self.create_subscription(DynamicJointState, "/dynamic_joint_states", self.on_dynamic_state, 10)
        self.create_timer(1.0 / RATE_HZ, self.update)
        self.get_logger().info(
            "Motor 7 manual guard: absolute 0..400 mm, positive toward peeler, "
            "450 mm/s, 225 mm/s²; Motor 1 must be within 0..150 mm for movement."
        )

    def on_dynamic_state(self, message: DynamicJointState) -> None:
        try:
            index = message.joint_names.index(JOINT)
            interfaces = message.interface_values[index]
            status = interfaces.values[interfaces.interface_names.index("motor7_status")]
        except (ValueError, IndexError):
            return
        if math.isfinite(status):
            self.status = int(status)
            self.status_time = self.get_clock().now()

    def drive_ready(self) -> bool:
        return (
            self.status is not None
            and (self.status & 0x006F) == 0x0027
            and self.status_time is not None
            and (self.get_clock().now() - self.status_time).nanoseconds <= 250_000_000
        )

    def on_joint_state(self, message: JointState) -> None:
        if "motor1_motor2" in message.name:
            motor1_index = message.name.index("motor1_motor2")
            if motor1_index < len(message.position) and math.isfinite(message.position[motor1_index]):
                self.motor1_position = message.position[motor1_index]
                self.motor1_feedback_time = self.get_clock().now()
        try:
            value = message.position[message.name.index(JOINT)]
        except (ValueError, IndexError):
            return
        if not math.isfinite(value):
            return
        now = self.get_clock().now()
        if not self.drive_ready():
            self.stable_samples = 0
            return
        if self.feedback is not None and abs(value - self.feedback) <= 0.001:
            self.stable_samples += 1
        else:
            self.stable_samples = 1
        self.feedback = value
        self.feedback_time = now
        if not self.operator_command_received:
            self.command = value
            self.target = value
            self.velocity = 0.0
            self.zero_publisher.publish(Float64(data=self.origin))

    def on_target(self, message: Float64) -> None:
        target_mm = message.data
        if not math.isfinite(target_mm) or not 0.0 <= target_mm <= self.active_limit_mm:
            self.get_logger().error(
                f"Rejected Motor 7 target: range is 0..{self.active_limit_mm:g} mm absolute"
            )
            return
        if abs(target_mm - round(target_mm, 3)) > 1e-9:
            self.get_logger().error("Rejected Motor 7 target: use 0.001 mm increments")
            return
        if self.origin is None or self.feedback_time is None or not self.drive_ready():
            self.get_logger().error("Rejected Motor 7 target: no enabled drive and valid feedback")
            return
        if (self.get_clock().now() - self.feedback_time).nanoseconds > 250_000_000:
            self.get_logger().error("Rejected Motor 7 target: feedback is stale")
            return
        moving = abs(target_mm / 1000.0 - self.feedback) > 1e-6
        if moving and not self.motor1_clearance_ready():
            self.get_logger().error(f"Rejected Motor 7 move: Motor 1 must have fresh feedback in 0..{self.motor1_clearance_max_mm:g} mm")
            return
        self.operator_command_received = True
        self.requires_motor1_clearance = moving
        self.target = target_mm / 1000.0
        self.get_logger().info(f"Accepted Motor 7 absolute target {target_mm:.3f} mm")

    def on_limit_command(self, message: Float64) -> None:
        value = message.data
        if not math.isfinite(value) or not 0.0 < value <= MAX_TRAVEL_MM:
            self.get_logger().error(f"Rejected Motor 7 travel limit: expected >0..{MAX_TRAVEL_MM:g} mm")
            return
        if self.origin is not None:
            if self.target is not None and self.target * 1000.0 > value + 1e-9:
                self.get_logger().error("Rejected Motor 7 travel limit: current target exceeds it")
                return
            if self.feedback is not None and self.feedback * 1000.0 > value + 0.002:
                self.get_logger().error("Rejected Motor 7 travel limit: measured position exceeds it")
                return
        self.active_limit_mm = value
        self.limit_publisher.publish(Float64(data=value))
        self.get_logger().info(f"Motor 7 absolute position limit set to 0..{value:g} mm")

    def on_speed_command(self, message: Float64) -> None:
        value = message.data
        if not math.isfinite(value) or not MIN_SPEED_M_S * 1000.0 <= value <= MAX_SPEED_M_S * 1000.0:
            self.get_logger().error("Rejected Motor 7 speed: expected 0.1..600 mm/s")
            return
        if (self.command is None or self.target is None or abs(self.velocity) > 1e-9
                or abs(self.target - self.command) > 1e-8):
            self.get_logger().error("Rejected Motor 7 speed: wait for the commanded move to stop")
            return
        self.max_velocity_m_s = value / 1000.0
        self.speed_publisher.publish(Float64(data=value))
        self.get_logger().info(f"Motor 7 speed cap set to {value:g} mm/s")

    def on_motor1_clearance_command(self, message: Float64) -> None:
        value = message.data
        if not math.isfinite(value) or not 0.0 <= value <= MAX_MOTOR1_CLEARANCE_MM:
            self.get_logger().error("Rejected Motor 1 clearance limit: expected 0..400 mm")
            return
        self.motor1_clearance_max_mm = value
        self.motor1_clearance_publisher.publish(Float64(data=value))
        self.get_logger().info(f"Motor 7 requires Motor 1 in 0..{value:g} mm for movement")

    def update(self) -> None:
        if self.command is None or self.target is None:
            return
        if (not self.drive_ready() or self.feedback_time is None
                or (self.get_clock().now() - self.feedback_time).nanoseconds > 250_000_000):
            # Never resume an unfinished target automatically after feedback
            # or the drive's enabled state disappears.
            self.operator_command_received = False
            if self.feedback is not None:
                self.command = self.feedback
                self.target = self.feedback
            self.velocity = 0.0
            self.requires_motor1_clearance = False
            return
        if self.requires_motor1_clearance and not self.motor1_clearance_ready():
            self.get_logger().error("Motor 7 move stopped: Motor 1 left the permitted clearance range")
            self.command = self.feedback
            self.target = self.feedback
            self.velocity = 0.0
            self.operator_command_received = False
            self.requires_motor1_clearance = False
            self.raw_publisher.publish(Float64MultiArray(data=[self.command]))
            return
        dt = 1.0 / RATE_HZ
        error = self.target - self.command
        if abs(error) < 1e-12 and abs(self.velocity) < 1e-12:
            self.command = self.target
            self.velocity = 0.0
            self.requires_motor1_clearance = False
        else:
            direction = 1.0 if error >= 0 else -1.0
            stopping_distance = self.velocity**2 / (2.0 * ACCEL_M_S2)
            if self.velocity * direction < 0:
                acceleration = direction * ACCEL_M_S2
            elif abs(error) <= stopping_distance:
                acceleration = -math.copysign(ACCEL_M_S2, self.velocity)
            else:
                acceleration = direction * ACCEL_M_S2
            next_velocity = max(-self.max_velocity_m_s, min(self.max_velocity_m_s, self.velocity + acceleration * dt))
            next_position = self.command + next_velocity * dt
            if direction * (self.target - next_position) <= 0:
                next_position = self.target
                next_velocity = 0.0
            self.command = next_position
            self.velocity = next_velocity
        self.raw_publisher.publish(Float64MultiArray(data=[self.command]))

    def motor1_clearance_ready(self) -> bool:
        return (self.motor1_position is not None
                and self.motor1_feedback_time is not None
                and (self.get_clock().now() - self.motor1_feedback_time).nanoseconds <= 250_000_000
                and 0.0 <= self.motor1_position * 1000.0 <= self.motor1_clearance_max_mm)


def main() -> None:
    rclpy.init()
    node = Motor7PositionGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
