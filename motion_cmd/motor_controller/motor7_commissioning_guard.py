"""Small feedback-relative Motor 7 test; never commands another drive."""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray


JOINT = "motor7_joint"
PUBLIC_TOPIC = "/motor7_commissioning/offset_mm"
RAW_TOPIC = "/motor7_raw_position_controller/commands"
MAX_OFFSET_MM = 0.5
SPEED_M_S = 0.001
ACCEL_M_S2 = 0.005
RATE_HZ = 200.0


class Motor7CommissioningGuard(Node):
    def __init__(self) -> None:
        super().__init__("motor7_commissioning_guard")
        # Read-only PREOP position was -162396 counts; 0.0012 mm/count.
        self.declare_parameter("expected_start_mm", -194.8752)
        self.declare_parameter("start_tolerance_mm", 5.0)
        self.expected_start_m = float(self.get_parameter("expected_start_mm").value) / 1000.0
        self.start_tolerance_m = float(self.get_parameter("start_tolerance_mm").value) / 1000.0
        self.origin = None
        self.feedback = None
        self.feedback_time = None
        self.command = None
        self.target = None
        self.velocity = 0.0
        self.has_command = False
        self.valid_samples = 0
        self.publisher = self.create_publisher(Float64MultiArray, RAW_TOPIC, 10)
        self.create_subscription(Float64, PUBLIC_TOPIC, self.on_offset, 10)
        self.create_subscription(JointState, "/joint_states", self.on_feedback, 10)
        self.create_timer(1.0 / RATE_HZ, self.update)
        self.get_logger().info(
            "Motor 7 commissioning: startup-relative ±0.5 mm, 1 mm/s, 5 mm/s²; "
            f"expected start {self.expected_start_m * 1000:.4f} mm"
        )

    def on_feedback(self, message: JointState) -> None:
        try:
            position = message.position[message.name.index(JOINT)]
        except (ValueError, IndexError):
            return
        if not math.isfinite(position):
            return
        if abs(position - self.expected_start_m) > self.start_tolerance_m + MAX_OFFSET_MM / 1000.0:
            self.valid_samples = 0
            return
        self.feedback = position
        self.feedback_time = self.get_clock().now()
        self.valid_samples += 1
        if not self.has_command:
            self.origin = position
            self.command = position
            self.target = position
            self.velocity = 0.0

    def on_offset(self, message: Float64) -> None:
        offset = message.data
        if not math.isfinite(offset) or abs(offset) > MAX_OFFSET_MM:
            self.get_logger().error("Rejected offset: permitted range is -0.5..0.5 mm")
            return
        if abs(offset - round(offset, 3)) > 1e-9:
            self.get_logger().error("Rejected offset: use 0.001 mm increments")
            return
        if self.valid_samples < 5 or self.origin is None or self.feedback_time is None:
            self.get_logger().error("Rejected offset: waiting for valid Motor 7 feedback")
            return
        if (self.get_clock().now() - self.feedback_time).nanoseconds > 250_000_000:
            self.get_logger().error("Rejected offset: Motor 7 feedback is stale")
            return
        self.has_command = True
        self.target = self.origin + offset / 1000.0
        self.get_logger().info(f"Accepted Motor 7 startup-relative offset {offset:.3f} mm")

    def update(self) -> None:
        if self.command is None or self.target is None or self.feedback_time is None:
            return
        if (self.get_clock().now() - self.feedback_time).nanoseconds > 250_000_000:
            return
        dt = 1.0 / RATE_HZ
        error = self.target - self.command
        if abs(error) < 1e-12 and abs(self.velocity) < 1e-12:
            self.command = self.target
            self.velocity = 0.0
        else:
            direction = 1.0 if error >= 0 else -1.0
            stopping_distance = self.velocity**2 / (2.0 * ACCEL_M_S2)
            if self.velocity * direction < 0:
                acceleration = direction * ACCEL_M_S2
            elif abs(error) <= stopping_distance:
                acceleration = -math.copysign(ACCEL_M_S2, self.velocity)
            else:
                acceleration = direction * ACCEL_M_S2
            next_velocity = max(-SPEED_M_S, min(SPEED_M_S, self.velocity + acceleration * dt))
            next_position = self.command + next_velocity * dt
            if direction * (self.target - next_position) <= 0:
                next_position = self.target
                next_velocity = 0.0
            self.command = next_position
            self.velocity = next_velocity
        self.publisher.publish(Float64MultiArray(data=[self.command]))


def main() -> None:
    rclpy.init()
    node = Motor7CommissioningGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
