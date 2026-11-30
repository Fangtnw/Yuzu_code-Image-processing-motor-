"""Bounded, velocity/acceleration-limited command proxy for AZD3A Axis 1."""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray


# Manufacturer envelope for Motor 1's EZSM3LD040AZAK linear slide.
HARD_MIN_POSITION_M = 0.0
# No maximum acceleration is published on the actuator product page. This
# software ceiling limits launch overrides; the active default is the gentler
# one-second ramp to the configured speed cap.
HARD_MAX_POSITION_M = 0.400
HARD_MAX_VELOCITY_M_S = 0.600
MAX_CONFIGURED_ACCELERATION_M_S2 = 0.600
MIN_TRAVEL_INCREMENT_M = 0.0000012

# Requirement-based assembled-machine defaults. The full 400 mm actuator
# stroke remains the hardware envelope; the assembled-machine default can be
# adjusted through the guarded limit topic while the drive is running.
DEFAULT_MIN_POSITION_M = 0.0
DEFAULT_MAX_POSITION_M = 0.250
DEFAULT_MAX_VELOCITY_M_S = 0.450
DEFAULT_MAX_ACCELERATION_M_S2 = 0.225
UPDATE_RATE_HZ = 200.0
PUBLIC_TOPIC = "/motor1_position_controller/commands"
EXTERNAL_TOPIC = "/yuzu/motor1/target_position_mm"
LEGACY_PUBLIC_TOPIC = "/axis1_position_controller/commands"
RAW_TOPIC = "/motor1_raw_position_controller/commands"
LEGACY_RAW_TOPIC = "/axis1_raw_position_controller/commands"
MAX_LIMIT_COMMAND_TOPIC = "/yuzu/motor1/set_max_position_mm"
MAX_LIMIT_STATUS_TOPIC = "/yuzu/motor1/max_position_mm"
SPEED_COMMAND_TOPIC = "/yuzu/motor1/set_max_velocity_mm_s"
SPEED_STATUS_TOPIC = "/yuzu/motor1/max_velocity_mm_s"


class Axis1CommandGuard(Node):
    def __init__(self) -> None:
        super().__init__("azd3a_motor1_position_guard")
        self.measured_position = None
        self.command_position = None
        self.target_position = None
        self.command_velocity = 0.0
        self.operator_command_received = False
        self.feedback_joint_name = self.declare_parameter(
            "feedback_joint_name", "axis1_joint"
        ).value

        self.min_position = self.declare_parameter(
            "min_position_m", DEFAULT_MIN_POSITION_M
        ).value
        self.max_position = self.declare_parameter(
            "max_position_m", DEFAULT_MAX_POSITION_M
        ).value
        self.max_velocity = self.declare_parameter(
            "max_velocity_m_s", DEFAULT_MAX_VELOCITY_M_S
        ).value
        self.max_acceleration = self.declare_parameter(
            "max_acceleration_m_s2", DEFAULT_MAX_ACCELERATION_M_S2
        ).value
        self.validate_limits()

        self.raw_publisher = self.create_publisher(Float64MultiArray, RAW_TOPIC, 10)
        self.legacy_raw_publisher = self.create_publisher(Float64MultiArray, LEGACY_RAW_TOPIC, 10)
        limit_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.max_limit_publisher = self.create_publisher(Float64, MAX_LIMIT_STATUS_TOPIC, limit_qos)
        self.max_limit_publisher.publish(Float64(data=self.max_position * 1000.0))
        self.speed_status_publisher = self.create_publisher(Float64, SPEED_STATUS_TOPIC, limit_qos)
        self.speed_status_publisher.publish(Float64(data=self.max_velocity * 1000.0))
        self.create_subscription(Float64, MAX_LIMIT_COMMAND_TOPIC, self.on_max_limit_command, 10)
        self.create_subscription(Float64, SPEED_COMMAND_TOPIC, self.on_speed_command, 10)
        self.create_subscription(Float64MultiArray, PUBLIC_TOPIC, self.on_command, 10)
        self.create_subscription(Float64MultiArray, LEGACY_PUBLIC_TOPIC, self.on_command, 10)
        self.create_subscription(Float64, EXTERNAL_TOPIC, self.on_external_command, 10)
        self.create_subscription(JointState, "/joint_states", self.on_joint_state, 10)
        self.create_timer(1.0 / UPDATE_RATE_HZ, self.update_command)

        self.get_logger().info(
            f"Axis 1 guard active: position {self.min_position * 1000:.3f}.."
            f"{self.max_position * 1000:.3f} mm, velocity "
            f"{self.max_velocity * 1000:.3f} mm/s, acceleration "
            f"{self.max_acceleration:.3f} m/s^2"
        )

    def validate_limits(self) -> None:
        if not (
            HARD_MIN_POSITION_M <= self.min_position < self.max_position
            <= HARD_MAX_POSITION_M
        ):
            raise ValueError("Configured position range exceeds the 0..400 mm stroke")
        if not 0.0 < self.max_velocity <= HARD_MAX_VELOCITY_M_S:
            raise ValueError("Configured velocity exceeds the 600 mm/s specification")
        if not 0.0 < self.max_acceleration <= MAX_CONFIGURED_ACCELERATION_M_S2:
            raise ValueError("Configured acceleration exceeds the guarded Motor 1 profile")

    def on_joint_state(self, message: JointState) -> None:
        try:
            index = message.name.index(self.feedback_joint_name)
            position = message.position[index]
        except (ValueError, IndexError):
            return
        if not math.isfinite(position):
            return
        self.measured_position = position
        if not self.operator_command_received:
            # Before the first operator target, continuously follow feedback.
            # EtherCAT may publish a temporary zero before the slave reaches
            # OP; latching only the first sample would preserve that false
            # zero and prevent safe synchronization at a retained position.
            self.command_position = position
            self.target_position = position
            self.command_velocity = 0.0

    def on_command(self, message: Float64MultiArray) -> None:
        if len(message.data) != 1 or not math.isfinite(message.data[0]):
            self.get_logger().error("REJECTED Axis 1 command: expected one finite value")
            return
        target = message.data[0]
        if not self.min_position <= target <= self.max_position:
            self.get_logger().error(
                f"REJECTED Axis 1 target {target:.6f} m: permitted range is "
                f"{self.min_position:.3f}..{self.max_position:.3f} m"
            )
            return
        increments = round(target / MIN_TRAVEL_INCREMENT_M)
        if abs(target - increments * MIN_TRAVEL_INCREMENT_M) > 1e-10:
            self.get_logger().error(
                "REJECTED Axis 1 target: value must align to a 1.2 um encoder count"
            )
            return
        if self.command_position is None:
            self.get_logger().error("REJECTED Axis 1 command: no measured feedback yet")
            return
        self.operator_command_received = True
        self.target_position = target
        self.get_logger().info(f"Accepted Axis 1 target {target * 1000:.3f} mm")

    def on_external_command(self, message: Float64) -> None:
        self.on_command(Float64MultiArray(data=[message.data / 1000.0]))

    def on_max_limit_command(self, message: Float64) -> None:
        requested_m = message.data / 1000.0
        if not math.isfinite(requested_m) or not self.min_position < requested_m <= HARD_MAX_POSITION_M:
            self.get_logger().error("REJECTED Motor 1 maximum: expected >0 and <=400 mm")
            return
        if self.target_position is not None and self.target_position > requested_m + 1e-10:
            self.get_logger().error("REJECTED Motor 1 maximum: current target exceeds requested limit")
            return
        self.max_position = requested_m
        self.max_limit_publisher.publish(Float64(data=message.data))
        self.get_logger().info(f"Motor 1 maximum position set to {message.data:.3f} mm")

    def on_speed_command(self, message: Float64) -> None:
        requested_mm_s = message.data
        if not math.isfinite(requested_mm_s) or not 0.0 < requested_mm_s <= 600.0:
            self.get_logger().error("REJECTED Motor 1 speed: expected >0..600 mm/s")
            return
        if (self.command_position is None or self.target_position is None or
                abs(self.command_velocity) > 1e-9 or
                abs(self.target_position - self.command_position) > 1e-8):
            self.get_logger().error("REJECTED Motor 1 speed: wait for the commanded move to stop")
            return
        self.max_velocity = requested_mm_s / 1000.0
        self.speed_status_publisher.publish(Float64(data=requested_mm_s))
        self.get_logger().info(f"Motor 1 speed cap set to {requested_mm_s:g} mm/s")

    def publish_raw(self) -> None:
        message = Float64MultiArray()
        message.data = [self.command_position]
        self.raw_publisher.publish(message)
        self.legacy_raw_publisher.publish(message)

    def update_command(self) -> None:
        if self.command_position is None or self.target_position is None:
            return

        dt = 1.0 / UPDATE_RATE_HZ
        error = self.target_position - self.command_position
        if abs(error) < 1e-10 and abs(self.command_velocity) < 1e-10:
            self.command_position = self.target_position
            self.command_velocity = 0.0
            self.publish_raw()
            return

        direction = 1.0 if error >= 0.0 else -1.0
        stopping_distance = (
            self.command_velocity * self.command_velocity
            / (2.0 * self.max_acceleration)
        )

        if self.command_velocity * direction < 0.0:
            acceleration = direction * self.max_acceleration
        elif abs(error) <= stopping_distance:
            acceleration = -math.copysign(
                self.max_acceleration, self.command_velocity
            )
        else:
            acceleration = direction * self.max_acceleration

        next_velocity = self.command_velocity + acceleration * dt
        next_velocity = max(
            -self.max_velocity, min(self.max_velocity, next_velocity)
        )
        next_position = self.command_position + next_velocity * dt

        if direction * (self.target_position - next_position) <= 0.0:
            next_position = self.target_position
            next_velocity = 0.0

        self.command_position = next_position
        self.command_velocity = next_velocity
        self.publish_raw()


def main() -> None:
    rclpy.init()
    node = Axis1CommandGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
