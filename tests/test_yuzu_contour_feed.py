import math
from pathlib import Path
import sys
import unittest


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "motion_cmd"))
from motor_controller.yuzu_contour_feed import ContourFeedProfile  # noqa: E402
from motor_controller.yuzu_contour_feed_preview import build_rows  # noqa: E402
from motor_controller.peeling_contour_plan import build_step3_actions, fade_speed_region, orbit_speed_region, interpolated_feed  # noqa: E402


def profile_data(radius=17.0):
    return [value for angle in range(0, 360, 5)
            for value in (angle,
                          radius * math.sin(math.radians(angle)),
                          radius * math.cos(math.radians(angle)))]


class ContourFeedTests(unittest.TestCase):
    def test_fade_speed_region_leads_offset_ramp_and_restores_normal_speed(self):
        self.assertEqual(fade_speed_region(-58, 10, 150, 5), "normal")
        self.assertEqual(fade_speed_region(-59, 10, 150, 5), "fade")
        self.assertEqual(fade_speed_region(-80, 10, 150, 5), "fade")
        self.assertEqual(fade_speed_region(-100, 10, 150, 5), "fade")
        self.assertEqual(fade_speed_region(-96, 5, 30, 5), "normal")
        self.assertEqual(fade_speed_region(-85, 0, 30, 5), "fade")
        self.assertEqual(orbit_speed_region(-90, "top", 10, 30, 5), "fade")
        self.assertEqual(orbit_speed_region(-79, "top", 10, 30, 5), "normal")

    def test_start_uses_camera_90_and_270_from_35_mm(self):
        profile = ContourFeedProfile(profile_data())
        targets = profile.targets_at_motor5(0, camera_angle_direction=1)
        self.assertEqual(targets["motor3_contour_angle_deg"], 90)
        self.assertEqual(targets["motor4_contour_angle_deg"], 270)
        self.assertEqual(targets["motor3_target_mm"], 15)
        self.assertEqual(targets["motor4_target_mm"], 15)

    def test_5_degree_measured_radius_and_periodic_wrap(self):
        data = profile_data()
        data[1:3] = [0, 16]
        data[4:6] = [18 * math.sin(math.radians(5)),
                     18 * math.cos(math.radians(5))]
        profile = ContourFeedProfile(data)
        self.assertAlmostEqual(profile.radius_mm(5), 18)
        self.assertAlmostEqual(profile.radius_mm(360), 16)
        with self.assertRaises(ValueError):
            profile.radius_mm(2.5)

    def test_angle_direction_is_explicit(self):
        profile = ContourFeedProfile(profile_data())
        self.assertEqual(profile.targets_at_motor5(-100, 1)["motor3_contour_angle_deg"], 190)
        self.assertEqual(profile.targets_at_motor5(-100, -1)["motor3_contour_angle_deg"], 350)
        self.assertEqual(profile.targets_at_motor5(-100, 1)["motor4_contour_angle_deg"], 10)
        self.assertEqual(profile.targets_at_motor5(-100, -1)["motor4_contour_angle_deg"], 170)

    def test_mirror_radii_are_averaged_per_blade(self):
        data = profile_data()
        for angle, radius in ((150, 16), (30, 18), (330, 15), (210, 17)):
            i = (angle // 5) * 3
            data[i + 1:i + 3] = [radius * math.sin(math.radians(angle)),
                                  radius * math.cos(math.radians(angle))]
        targets = ContourFeedProfile(data).targets_at_motor5(-60)
        self.assertEqual((targets["motor3_contour_angle_deg"],
                          targets["motor3_mirror_angle_deg"]), (150, 30))
        self.assertEqual((targets["motor4_contour_angle_deg"],
                          targets["motor4_mirror_angle_deg"]), (330, 210))
        self.assertEqual(targets["motor3_target_mm"], 15)
        self.assertEqual(targets["motor4_target_mm"], 16)

    def test_counterclockwise_sweep_uses_matching_asymmetric_contour_pairs(self):
        data = profile_data()
        for angle, radius in ((95, 14), (85, 16), (275, 13), (265, 15)):
            index = (angle // 5) * 3
            data[index + 1:index + 3] = [radius * math.sin(math.radians(angle)),
                                          radius * math.cos(math.radians(angle))]
        actions = build_step3_actions(data)
        profile = ContourFeedProfile(data)
        at_minus_5 = profile.targets_at_motor5(-5)
        self.assertEqual((at_minus_5["motor3_contour_angle_deg"],
                          at_minus_5["motor3_mirror_angle_deg"]), (95, 85))
        self.assertEqual((at_minus_5["motor4_contour_angle_deg"],
                          at_minus_5["motor4_mirror_angle_deg"]), (275, 265))
        self.assertEqual((actions[2].motor5_deg, actions[2].motor3_mm,
                          actions[2].motor4_mm), (-5, 17, 18))
        self.assertEqual(interpolated_feed(actions, -2.5), (16, 16.5))
        reverse_labels = profile.targets_at_motor5(-5, camera_angle_direction=-1)
        self.assertEqual((at_minus_5["motor3_target_mm"], at_minus_5["motor4_target_mm"]),
                         (reverse_labels["motor3_target_mm"], reverse_labels["motor4_target_mm"]))

    def test_missing_red_point_and_out_of_stroke_are_rejected(self):
        with self.assertRaises(ValueError):
            ContourFeedProfile(profile_data()[3:])
        with self.assertRaises(ValueError):
            ContourFeedProfile(profile_data(radius=1)).slide_target_mm(0)
        with self.assertRaises(ValueError):
            ContourFeedProfile(profile_data()).targets_at_motor5(-90, 0)

    def test_preview_covers_standby_through_overshoot_without_retract_motion(self):
        rows = build_rows(profile_data())
        self.assertEqual(len(rows), 21)
        self.assertEqual(rows[0]["motor5_deg"], 0)
        self.assertEqual(rows[-1]["motor5_deg"], -100)
        self.assertTrue(all(row["motor3_target_mm"] == 15 and
                            row["motor4_target_mm"] == 15 for row in rows))

    def test_out_of_stroke_error_identifies_blade_and_sweep_position(self):
        data = profile_data()
        for angle in (265, 275):
            i = (angle // 5) * 3
            data[i + 1:i + 3] = [math.sin(math.radians(angle)), math.cos(math.radians(angle))]
        with self.assertRaisesRegex(ValueError, "Motor 4 at Motor 5 -5 degrees.*31.000"):
            build_rows(data)

    def test_outer_surface_correction_resolves_live_sized_bottom_radius(self):
        data = profile_data()
        for angle in (0, 180):
            i = (angle // 5) * 3
            data[i + 1:i + 3] = [13.9 * math.sin(math.radians(angle)),
                                 13.9 * math.cos(math.radians(angle))]
        rows = build_rows(data)
        self.assertAlmostEqual(rows[18]["motor4_target_mm"], 18.1, places=3)
        self.assertAlmostEqual(build_rows(data, source_inset_mm=0)[18]["motor4_target_mm"], 21.1, places=3)

    def test_30_mm_slide_limit_accepts_boundary_and_rejects_beyond(self):
        self.assertEqual(ContourFeedProfile(profile_data(radius=2)).slide_target_mm(0), 30.0)
        with self.assertRaisesRegex(ValueError, "outside 0..30 mm"):
            ContourFeedProfile(profile_data(radius=1.9999)).slide_target_mm(0)

    def test_configured_peel_depth_is_added_once(self):
        rows = build_rows(profile_data(), peel_depth_mm=1)
        self.assertEqual(rows[0]["motor3_target_mm"], 16)
        with self.assertRaises(ValueError):
            build_rows(profile_data(), source_inset_mm=-1)

    def test_independent_signed_feed_corrections_are_guarded(self):
        actions = build_step3_actions(profile_data(), motor3_offset_mm=2.0,
                                      motor4_offset_mm=-1.0)
        self.assertEqual((actions[1].motor3_mm, actions[1].motor4_mm), (17.0, 14.0))
        self.assertEqual((actions[2].motor3_mm, actions[2].motor4_mm), (17.0, 14.0))
        self.assertEqual(interpolated_feed(actions, 0), (17.0, 14.0))
        with self.assertRaisesRegex(ValueError, "Motor 3.*outside 0..30 mm"):
            build_step3_actions(profile_data(radius=2), motor3_offset_mm=0.1)
        with self.assertRaisesRegex(ValueError, "Motor 4.*outside 0..30 mm"):
            build_step3_actions(profile_data(), motor4_offset_mm=-16.0)

    def test_top_bottom_offsets_peak_at_minus_90(self):
        actions = build_step3_actions(
            profile_data(), motor3_offset_mm=2, motor4_offset_mm=-1,
            motor3_initial_grip_offset_mm=1.5,
            motor4_initial_grip_offset_mm=-0.5)
        self.assertEqual((actions[1].phase, actions[1].motor5_deg,
                          actions[1].motor3_mm, actions[1].motor4_mm),
                         ("initial_grip", 0, 17.0, 14.0))
        self.assertEqual(interpolated_feed(actions, 0), (17.0, 14.0))
        self.assertEqual(interpolated_feed(actions, -5), (17.0, 14.0))
        self.assertEqual(interpolated_feed(actions, -90), (18.5, 13.5))
        self.assertEqual(interpolated_feed(actions, -95), (17.0, 14.0))
        with self.assertRaisesRegex(ValueError, "Motor 3 top/bottom target.*outside 0..30 mm"):
            build_step3_actions(profile_data(), motor3_initial_grip_offset_mm=16)

    def test_top_bottom_offset_ramps_on_both_sides(self):
        fading = build_step3_actions(profile_data(), motor3_initial_grip_offset_mm=4,
                                     initial_grip_fade_deg=20)
        self.assertEqual([interpolated_feed(fading, angle)[0]
                          for angle in (-70, -75, -80, -85, -90, -95, -100)],
                         [15, 16, 17, 18, 19, 18, 17])
        point = build_step3_actions(profile_data(), motor3_initial_grip_offset_mm=4,
                                    initial_grip_fade_deg=0)
        self.assertEqual([interpolated_feed(point, angle)[0]
                          for angle in (-85, -90, -95)], [15, 19, 15])
        with self.assertRaisesRegex(ValueError, "Top/bottom offset fade"):
            build_step3_actions(profile_data(), initial_grip_fade_deg=7)

    def test_top_start_grips_at_minus_90_and_fades_offset_during_cw_sweep(self):
        actions = build_step3_actions(profile_data(), mode="top",
                                      motor3_initial_grip_offset_mm=3.0,
                                      motor4_initial_grip_offset_mm=2.0,
                                      initial_grip_fade_deg=10)
        self.assertEqual((actions[0].phase, actions[0].motor5_deg, actions[0].command_motors),
                         ("top_setup", -90.0, (5,)))
        self.assertEqual((actions[1].motor5_deg, actions[1].motor3_mm, actions[1].motor4_mm),
                         (-90.0, 18.0, 17.0))
        self.assertEqual(interpolated_feed(actions, -85), (16.5, 16.0))
        self.assertEqual(interpolated_feed(actions, -80), (15.0, 15.0))
        self.assertEqual((actions[-4].motor5_deg, actions[-3].motor5_deg,
                          actions[-2].motor5_deg, actions[-1].motor5_deg),
                         (10.0, 0.0, 0.0, 0.0))
        self.assertEqual(actions[-1].command_motors, ())
        top_rows = build_rows(profile_data(), mode="top")
        self.assertEqual((top_rows[0]["motor3_contour_angle_deg"],
                          top_rows[0]["motor3_mirror_angle_deg"],
                          top_rows[0]["motor4_contour_angle_deg"],
                          top_rows[0]["motor4_mirror_angle_deg"]),
                         (180, 0, 0, 180))
        self.assertEqual(top_rows[-1]["motor4_contour_angle_deg"], 260)

    def test_step3_plan_returns_before_retracting_slides(self):
        actions = build_step3_actions(profile_data())
        self.assertEqual(len(actions), 25)
        self.assertEqual((actions[0].phase, actions[0].command_motors), ("standby", ()))
        self.assertEqual((actions[1].phase, actions[1].command_motors), ("initial_grip", (3, 4)))
        self.assertEqual(actions[2].command_motors, (3, 4, 5))
        self.assertEqual((actions[-3].phase, actions[-3].motor5_deg,
                          actions[-3].motor3_mm, actions[-3].motor4_mm,
                          actions[-3].command_motors),
                         ("return_to_release", -90, actions[-4].motor3_mm,
                          actions[-4].motor4_mm, (5,)))
        self.assertEqual((actions[-2].phase, actions[-2].motor5_deg,
                          actions[-2].command_motors), ("release", -90, (3, 4)))
        self.assertEqual((actions[-1].phase, actions[-1].motor5_deg,
                          actions[-1].command_motors), ("return_to_origin", 0, (5,)))

    def test_continuous_feed_interpolates_between_frozen_five_degree_samples(self):
        data = profile_data()
        angle = 95
        i = (angle // 5) * 3
        data[i + 1:i + 3] = [18 * math.sin(math.radians(angle)),
                             18 * math.cos(math.radians(angle))]
        actions = build_step3_actions(data)
        self.assertEqual(interpolated_feed(actions, 0), (15, 15))
        self.assertEqual(interpolated_feed(actions, -2.5),
                         (round((actions[1].motor3_mm + actions[2].motor3_mm) / 2, 4),
                          round((actions[1].motor4_mm + actions[2].motor4_mm) / 2, 4)))
        self.assertEqual(interpolated_feed(actions, -100), (15, 15))
        with self.assertRaises(ValueError):
            interpolated_feed(actions, -100.1)


if __name__ == "__main__":
    unittest.main()
