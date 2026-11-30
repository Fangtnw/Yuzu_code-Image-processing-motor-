"""Runtime-zeroed, signed-angle guard for Motor 5 in the combined backend."""

import math

import rclpy
from control_msgs.msg import DynamicJointState
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Empty, Float64, Float64MultiArray


COMMAND_TOPIC = "/motor5_position_controller/commands_deg"
MANUAL_STEP_TOPIC = "/motor5_position_controller/manual_step_deg"
SET_ZERO_TOPIC = "/motor5_position_controller/set_zero"
EXTERNAL_COMMAND_TOPIC = "/yuzu/motor5/target_position_deg"
SWEEP_SPEED_TOPIC = "/yuzu/motor5/max_velocity_deg_s"
EXTERNAL_STEP_TOPIC = "/yuzu/motor5/jog_deg"
EXTERNAL_ZERO_TOPIC = "/yuzu/motor5/set_zero"
ZERO_POSITION_TOPIC = "/yuzu/motor5/zero_position_rad"
MIN_LIMIT_COMMAND_TOPIC = "/yuzu/motor5/set_min_angle_deg"
MIN_LIMIT_STATUS_TOPIC = "/yuzu/motor5/min_angle_deg"
RAW_TOPIC = "/motor5_raw_position_controller/commands"
JOINT_NAME = "motor4_joint"
INTERFACE_NAME = "motor5_position"
HARD_ANGLE_DEG = 180.0
MAX_ANGLE_DEG = 45.0
DEFAULT_MIN_ANGLE_DEG = -180.0
MAX_VELOCITY_RPM = 150.0
DEFAULT_MANUAL_VELOCITY_RPM = 20.0
MAX_ACCELERATION_RPM_S = 300.0
UPDATE_RATE_HZ = 200.0


class Motor5PositionGuard(Node):
    def __init__(self) -> None:
        super().__init__("azd3a_motor5_position_guard")
        self.measured_position = None
        self.origin = None
        self.command_position = None
        self.target_position = None
        self.command_velocity = 0.0
        self.manual_step_active = False
        self.min_angle_deg = DEFAULT_MIN_ANGLE_DEG
        self.max_velocity_deg_s = DEFAULT_MANUAL_VELOCITY_RPM * 6.0
        self.raw_publisher = self.create_publisher(Float64MultiArray, RAW_TOPIC, 10)
        zero_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.zero_publisher = self.create_publisher(Float64, ZERO_POSITION_TOPIC, zero_qos)
        self.min_limit_publisher = self.create_publisher(Float64, MIN_LIMIT_STATUS_TOPIC, zero_qos)
        self.min_limit_publisher.publish(Float64(data=self.min_angle_deg))
        self.create_subscription(Float64, MIN_LIMIT_COMMAND_TOPIC, self.on_min_limit_command, 10)
        self.create_subscription(Float64, COMMAND_TOPIC, self.on_command, 10)
        self.create_subscription(Float64, EXTERNAL_COMMAND_TOPIC, self.on_command, 10)
        self.create_subscription(Float64, SWEEP_SPEED_TOPIC, self.on_speed_limit, 10)
        self.create_subscription(Float64, MANUAL_STEP_TOPIC, self.on_manual_step, 10)
        self.create_subscription(Float64, EXTERNAL_STEP_TOPIC, self.on_manual_step, 10)
        self.create_subscription(Empty, SET_ZERO_TOPIC, self.on_set_zero, 10)
        self.create_subscription(Empty, EXTERNAL_ZERO_TOPIC, self.on_set_zero, 10)
        self.create_subscription(
            DynamicJointState, "/dynamic_joint_states", self.on_dynamic_state, 10
        )
        self.create_timer(1.0 / UPDATE_RATE_HZ, self.update)
        self.get_logger().info(
            f"Motor 5 guard ready: operator zero required, {self.min_angle_deg:g}..+{MAX_ANGLE_DEG:g} degrees, "
            "150 rpm maximum, 20 rpm default manual speed, 300 rpm/s software ramp"
        )

    def on_dynamic_state(self, message: DynamicJointState) -> None:
        try:
            joint_index = message.joint_names.index(JOINT_NAME)
            interfaces = message.interface_values[joint_index]
            interface_index = interfaces.interface_names.index(INTERFACE_NAME)
            position = interfaces.values[interface_index]
        except (ValueError, IndexError):
            return
        if not math.isfinite(position):
            return
        self.measured_position = position
        if self.origin is None and not self.manual_step_active:
            self.command_position = position
            self.target_position = position
            self.command_velocity = 0.0

    def on_set_zero(self, _message: Empty) -> None:
        if self.measured_position is None:
            self.get_logger().error("REJECTED Motor 5 zero: no valid feedback yet")
            return
        if abs(self.command_velocity) > 1e-9:
            self.get_logger().error("REJECTED Motor 5 zero: commanded motion is active")
            return
        self.origin = self.measured_position
        self.zero_publisher.publish(Float64(data=self.origin))
        self.manual_step_active = False
        self.command_position = self.measured_position
        self.target_position = self.measured_position
        self.command_velocity = 0.0
        self.get_logger().info("Motor 5 runtime origin captured at current position")

    def on_command(self, message: Float64) -> None:
        offset_deg = message.data
        if not math.isfinite(offset_deg) or not self.min_angle_deg <= offset_deg <= MAX_ANGLE_DEG:
            self.get_logger().error(
                f"REJECTED Motor 5 angle: permitted range is {self.min_angle_deg:g}..+{MAX_ANGLE_DEG:g} degrees")
            return
        if self.origin is None or self.command_position is None:
            self.get_logger().error("REJECTED Motor 5 angle: set the runtime zero first")
            return
        self.target_position = self.origin + math.radians(offset_deg)
        self.get_logger().info(f"Accepted Motor 5 signed angle {offset_deg:.3f} deg")

    def on_min_limit_command(self, message: Float64) -> None:
        value = message.data
        if not math.isfinite(value) or not -HARD_ANGLE_DEG <= value <= 0.0:
            self.get_logger().error("REJECTED Motor 5 minimum: expected -180..0 degrees")
            return
        if (self.origin is not None and self.target_position is not None
                and math.degrees(self.target_position - self.origin) < value - 1e-8):
            self.get_logger().error("REJECTED Motor 5 minimum: current target exceeds requested limit")
            return
        self.min_angle_deg = value
        self.min_limit_publisher.publish(Float64(data=value))
        self.get_logger().info(f"Motor 5 minimum angle set to {value:g} degrees")

    def on_speed_limit(self, message: Float64) -> None:
        value = message.data
        if not math.isfinite(value) or not 1.0 <= value <= MAX_VELOCITY_RPM * 6.0:
            self.get_logger().error("REJECTED Motor 5 speed limit: expected 1..900 deg/s")
            return
        self.max_velocity_deg_s = value
        self.get_logger().info(f"Motor 5 speed limit {value:.2f} deg/s")

    def on_manual_step(self, message: Float64) -> None:
        """Jog relative to the current position before the operator defines zero."""
        step_deg = message.data
        if not math.isfinite(step_deg) or not -HARD_ANGLE_DEG <= step_deg <= HARD_ANGLE_DEG:
            self.get_logger().error("REJECTED Motor 5 manual step: permitted range is -180..180 degrees")
            return
        if self.command_position is None or self.measured_position is None:
            self.get_logger().error("REJECTED Motor 5 manual step: no valid feedback yet")
            return
        target = self.measured_position + math.radians(step_deg)
        if (self.origin is not None and
                not self.min_angle_deg - 1e-8 <= math.degrees(target - self.origin) <= MAX_ANGLE_DEG + 1e-8):
            self.get_logger().error(
                f"REJECTED Motor 5 manual step: target outside {self.min_angle_deg:g}..+{MAX_ANGLE_DEG:g} degrees")
            return
        self.target_position = target
        self.manual_step_active = True
        self.get_logger().info(f"Accepted Motor 5 manual step {step_deg:+.3f} deg")

    def publish(self) -> None:
        message = Float64MultiArray()
        message.data = [self.command_position]
        self.raw_publisher.publish(message)

    def update(self) -> None:
        if self.command_position is None or self.target_position is None:
            return
        dt = 1.0 / UPDATE_RATE_HZ
        error = self.target_position - self.command_position
        max_velocity = math.radians(self.max_velocity_deg_s)
        max_acceleration = MAX_ACCELERATION_RPM_S * math.pi / 30.0
        if abs(error) < 1e-10 and abs(self.command_velocity) < 1e-10:
            self.command_position = self.target_position
            self.command_velocity = 0.0
            self.publish()
            return
        direction = 1.0 if error >= 0.0 else -1.0
        stopping_distance = self.command_velocity**2 / (2.0 * max_acceleration)
        if abs(self.command_velocity) > max_velocity:
            # A lower cap must brake through the configured ramp, not clamp
            # velocity in one 5 ms update.
            acceleration = -math.copysign(max_acceleration, self.command_velocity)
        elif self.command_velocity * direction < 0.0:
            acceleration = direction * max_acceleration
        elif abs(error) <= stopping_distance:
            acceleration = -math.copysign(max_acceleration, self.command_velocity)
        else:
            acceleration = direction * max_acceleration
        velocity = self.command_velocity + acceleration * dt
        if abs(self.command_velocity) <= max_velocity:
            velocity = max(-max_velocity, min(max_velocity, velocity))
        elif abs(velocity) < max_velocity:
            velocity = math.copysign(max_velocity, velocity)
        position = self.command_position + velocity * dt
        if direction * (self.target_position - position) <= 0.0:
            position = self.target_position
            velocity = 0.0
        self.command_position = position
        self.command_velocity = velocity
        self.publish()


def main() -> None:
    rclpy.init()
    node = Motor5PositionGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
