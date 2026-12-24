from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "motion_cmd"))
from motor_controller.yuzu_motor1_reference import Motor1CameraReference


class Motor1ReferenceTests(unittest.TestCase):
    def test_lift_input_is_upward_distance_from_insertion(self):
        targets = Motor1CameraReference().targets(-30, 155)
        self.assertAlmostEqual(targets["insertion_target_mm"], 234.0, delta=0.0006)
        self.assertAlmostEqual(targets["lift_target_mm"], 79.0, delta=0.0006)
        self.assertEqual(targets["lift_distance_mm"], 155)

    def test_absolute_lift_target_uses_encoder_coordinate(self):
        targets = Motor1CameraReference().targets(-30, lift_target_mm=155)
        self.assertAlmostEqual(targets["insertion_target_mm"], 234.0, delta=0.0006)
        self.assertAlmostEqual(targets["lift_target_mm"], 155.0, delta=0.0006)
        self.assertAlmostEqual(targets["lift_distance_mm"], 79.0, delta=0.0006)
        with self.assertRaises(ValueError):
            Motor1CameraReference().targets(-30, lift_target_mm=234)
        with self.assertRaises(ValueError):
            Motor1CameraReference().targets(-30, lift_target_mm=-1)

    def test_fixed_pickup_target_overrides_camera_offset(self):
        reference = Motor1CameraReference()
        first = reference.targets(-30, insertion_target_mm=220)
        second = reference.targets(20, insertion_target_mm=220)
        self.assertAlmostEqual(first["insertion_target_mm"], 220, delta=0.0006)
        self.assertAlmostEqual(second["insertion_target_mm"], 220, delta=0.0006)
        self.assertAlmostEqual(first["lift_target_mm"], 65, delta=0.0012)
        with self.assertRaises(ValueError):
            reference.targets(-30, insertion_target_mm=0)

    def test_camera_offset_target_accounts_for_detector_inset(self):
        targets = Motor1CameraReference().targets(20, 120)
        self.assertAlmostEqual(targets["insertion_target_mm"], 184.0, delta=0.0006)
        self.assertAlmostEqual(targets["lift_target_mm"], 64.0, delta=0.0006)
        self.assertEqual(targets["y_offset_mm"], 20)

    def test_camera_offset_is_signed_and_depth_is_relative_to_outer_top(self):
        target = Motor1CameraReference(pierce_depth_mm=5).targets(-10)[
            "insertion_target_mm"]
        self.assertAlmostEqual(target, 216.0, delta=0.0006)
        extra = Motor1CameraReference(allowance_mm=2).targets(-10)[
            "insertion_target_mm"]
        self.assertAlmostEqual(extra, 216.0, delta=0.0006)

    def test_signed_placement_correction_changes_insert_and_lift_targets(self):
        targets = Motor1CameraReference(placement_offset_mm=-2.0).targets(-30, 150)
        self.assertAlmostEqual(targets["insertion_target_mm"], 232.0, delta=0.0006)
        self.assertAlmostEqual(targets["lift_target_mm"], 82.0, delta=0.0006)
        with self.assertRaisesRegex(ValueError, "placement correction"):
            Motor1CameraReference(placement_offset_mm=float("nan")).targets(-30)

    def test_camera_target_rejects_invalid_calibration_and_stroke(self):
        for kwargs, offset in (({"frame_center_position_mm": 0}, 10),
                               ({}, float("nan")),
                               ({"frame_center_position_mm": 390}, -20),
                               ({"offset_multiplier": 0}, 10)):
            with self.subTest(kwargs=kwargs, offset=offset), self.assertRaises(ValueError):
                Motor1CameraReference(**kwargs).targets(offset)

    def test_rejects_invalid_lift(self):
        self.assertAlmostEqual(Motor1CameraReference().targets(-30, 155)["lift_target_mm"],
                               79.0, delta=0.0006)
        self.assertAlmostEqual(Motor1CameraReference().targets(-30, 200)["lift_target_mm"],
                               34.0, delta=0.0006)
        with self.assertRaises(ValueError):
            Motor1CameraReference().targets(-30, 235)
        with self.assertRaises(ValueError):
            Motor1CameraReference().targets(-30, 0)
        with self.assertRaises(ValueError):
            Motor1CameraReference().targets(-30, 0.00001)


if __name__ == "__main__":
    unittest.main()
