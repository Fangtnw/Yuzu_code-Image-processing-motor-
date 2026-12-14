"""Check Motor 7 absolute limits and Motor 1 interlock without EtherCAT."""

import ast
from pathlib import Path
from types import ModuleType, SimpleNamespace
import unittest


SOURCE = Path(__file__).resolve().parents[1] / "motion_cmd/motor_controller/motor7_transfer_slide_guard.py"


def load_guard():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    tree.body = [node for node in tree.body if not (
        isinstance(node, ast.ImportFrom) and node.module.split(".")[0] in
        {"rclpy", "control_msgs", "sensor_msgs", "std_msgs"}
        or isinstance(node, ast.Import) and any(alias.name == "rclpy" for alias in node.names)
    )]
    module = ModuleType("offline_motor7_guard")
    module.__dict__.update(Node=object, DynamicJointState=SimpleNamespace,
                           JointState=SimpleNamespace, Float64=SimpleNamespace,
                           Float64MultiArray=SimpleNamespace,
                           QoSProfile=SimpleNamespace, DurabilityPolicy=SimpleNamespace)
    exec(compile(tree, str(SOURCE), "exec"), module.__dict__)
    return module


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message.data)


class Motor7GuardTests(unittest.TestCase):
    def setUp(self):
        self.module = load_guard()
        self.guard = self.module.Motor7PositionGuard.__new__(self.module.Motor7PositionGuard)
        self.errors = []
        self.guard.get_logger = lambda: SimpleNamespace(
            error=self.errors.append, info=lambda _message: None)
        self.guard.active_limit_mm = 400.0
        self.guard.max_velocity_m_s = 0.450
        self.guard.origin = 0.0
        self.guard.feedback = 0.1908444
        self.guard.target = self.guard.feedback
        self.guard.command = self.guard.feedback
        self.guard.velocity = 0.0
        self.guard.limit_publisher = Publisher()
        self.guard.speed_publisher = Publisher()
        self.guard.motor1_clearance_publisher = Publisher()
        self.guard.motor1_clearance_max_mm = 150.0

    def test_limit_can_be_reduced_but_not_exceed_stroke(self):
        self.guard.on_limit_command(SimpleNamespace(data=401.0))
        self.assertEqual(self.guard.active_limit_mm, 400.0)
        self.assertFalse(self.guard.limit_publisher.messages)
        self.guard.on_limit_command(SimpleNamespace(data=300.0))
        self.assertEqual(self.guard.active_limit_mm, 300.0)
        self.assertEqual(self.guard.limit_publisher.messages, [300.0])

    def test_limit_cannot_exclude_current_target(self):
        self.guard.target = 0.300
        self.guard.on_limit_command(SimpleNamespace(data=250.0))
        self.assertEqual(self.guard.active_limit_mm, 400.0)

    def test_long_target_requires_motor1_at_home(self):
        class Instant:
            def __sub__(self, _other):
                return SimpleNamespace(nanoseconds=0)

        self.guard.active_limit_mm = 400.0
        self.guard.feedback_time = Instant()
        self.guard.get_clock = lambda: SimpleNamespace(now=Instant)
        self.guard.drive_ready = lambda: True
        self.guard.motor1_clearance_ready = lambda: False
        self.guard.on_target(SimpleNamespace(data=192.0))
        self.assertEqual(self.guard.target, self.guard.feedback)
        self.guard.motor1_clearance_ready = lambda: True
        self.guard.on_target(SimpleNamespace(data=192.0))
        self.assertAlmostEqual(self.guard.target, 0.192)
        self.assertTrue(self.guard.requires_motor1_clearance)

    def test_absolute_target_rejects_out_of_range(self):
        self.guard.on_target(SimpleNamespace(data=-1.0))
        self.guard.on_target(SimpleNamespace(data=401.0))
        self.assertEqual(self.guard.target, self.guard.feedback)

    def test_small_move_also_requires_motor1_clearance(self):
        class Instant:
            def __sub__(self, _other):
                return SimpleNamespace(nanoseconds=0)

        self.guard.feedback_time = Instant()
        self.guard.get_clock = lambda: SimpleNamespace(now=Instant)
        self.guard.drive_ready = lambda: True
        self.guard.motor1_clearance_ready = lambda: False
        self.guard.on_target(SimpleNamespace(data=191.0))
        self.assertEqual(self.guard.target, self.guard.feedback)

    def test_absolute_endpoints_map_to_drive_coordinates(self):
        class Instant:
            def __sub__(self, _other):
                return SimpleNamespace(nanoseconds=0)

        self.guard.feedback_time = Instant()
        self.guard.get_clock = lambda: SimpleNamespace(now=Instant)
        self.guard.drive_ready = lambda: True
        self.guard.motor1_clearance_ready = lambda: True
        self.guard.on_target(SimpleNamespace(data=0.0))
        self.assertEqual(self.guard.target, 0.0)
        self.guard.on_target(SimpleNamespace(data=400.0))
        self.assertEqual(self.guard.target, 0.4)

    def test_speed_cannot_exceed_test_cap_or_change_during_motion(self):
        self.guard.on_speed_command(SimpleNamespace(data=700.0))
        self.assertEqual(self.guard.max_velocity_m_s, 0.450)
        self.guard.target = self.guard.origin + 0.0001
        self.guard.on_speed_command(SimpleNamespace(data=0.5))
        self.assertEqual(self.guard.max_velocity_m_s, 0.450)
        self.guard.target = self.guard.command
        self.guard.on_speed_command(SimpleNamespace(data=0.5))
        self.assertEqual(self.guard.max_velocity_m_s, 0.0005)

    def test_motor1_clearance_range_and_updates(self):
        class Instant:
            def __sub__(self, _other):
                return SimpleNamespace(nanoseconds=0)

        self.guard.get_clock = lambda: SimpleNamespace(now=Instant)
        self.guard.motor1_feedback_time = Instant()
        self.guard.motor1_position = 0.149
        self.assertTrue(self.guard.motor1_clearance_ready())
        self.guard.motor1_position = 0.151
        self.assertFalse(self.guard.motor1_clearance_ready())
        self.guard.on_motor1_clearance_command(SimpleNamespace(data=175.0))
        self.assertEqual(self.guard.motor1_clearance_publisher.messages, [175.0])
        self.assertTrue(self.guard.motor1_clearance_ready())
        self.guard.on_motor1_clearance_command(SimpleNamespace(data=401.0))
        self.assertEqual(self.guard.motor1_clearance_max_mm, 175.0)


if __name__ == "__main__":
    unittest.main()
