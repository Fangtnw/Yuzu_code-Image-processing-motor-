"""Print no-motion Motor 3/4 feed targets for one complete camera contour."""

import argparse
import time

from .yuzu_contour_feed import ContourFeedProfile
from .yuzu_motor5_orbit_plan import orbit_waypoints


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--motor3-center-mm", type=float, default=35.0,
                        help="Motor 3 blade distance from fruit center at slide 0 mm")
    parser.add_argument("--motor4-center-mm", type=float, default=35.0,
                        help="Motor 4 blade distance from fruit center at slide 0 mm")
    parser.add_argument("--source-inset-mm", type=float, default=3.0,
                        help="Detector's inward contour shift, restored for outer-surface feed")
    parser.add_argument("--peel-depth-mm", type=float, default=0.0,
                        help="Additional inward blade depth beyond the outer surface")
    parser.add_argument("--motor3-offset-mm", type=float, default=0.0,
                        help="Signed Motor 3 mechanical feed correction; positive moves inward")
    parser.add_argument("--motor4-offset-mm", type=float, default=0.0,
                        help="Signed Motor 4 mechanical feed correction; positive moves inward")
    parser.add_argument("--orbit-mode", choices=("side", "top"), default="side")
    parser.add_argument("--timeout-s", type=float, default=5.0)
    return parser


def build_rows(data, motor3_center_mm=35.0, motor4_center_mm=35.0,
               source_inset_mm=3.0, peel_depth_mm=0.0,
               motor3_offset_mm=0.0, motor4_offset_mm=0.0, mode="side"):
    profile = ContourFeedProfile(data, source_inset_mm, peel_depth_mm)
    return tuple(
        profile.targets_at_motor5(
            waypoint.motor5_target_deg,
            motor3_center_distance_mm=motor3_center_mm,
            motor4_center_distance_mm=motor4_center_mm,
            motor3_offset_mm=motor3_offset_mm,
            motor4_offset_mm=motor4_offset_mm,
        )
        for waypoint in orbit_waypoints(mode=mode)
        if waypoint.update_slides
    )


def main():
    args = build_parser().parse_args()
    if not 0.0 < args.timeout_s <= 60.0:
        raise SystemExit("--timeout-s must be within 0..60 seconds")

    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Float32MultiArray

    class ContourReader(Node):
        def __init__(self):
            super().__init__("yuzu_contour_feed_preview_reader")
            self.data = None
            self.create_subscription(Float32MultiArray, "/yuzu/contour_point_offsets",
                                     self.receive, 10)

        def receive(self, message):
            self.data = list(message.data)

    rclpy.init(args=[])
    node = ContourReader()
    try:
        deadline = time.monotonic() + args.timeout_s
        while node.data is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.data is None:
            raise RuntimeError("No complete /yuzu/contour_point_offsets message received")
        try:
            rows = build_rows(node.data, args.motor3_center_mm, args.motor4_center_mm,
                              args.source_inset_mm, args.peel_depth_mm,
                              args.motor3_offset_mm, args.motor4_offset_mm,
                              mode=args.orbit_mode)
        except ValueError as error:
            raise SystemExit(f"Contour feed preview rejected: {error}") from error
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    print(f"No motion commands. Outer-surface feed, source inset "
          f"{args.source_inset_mm:g} mm, peel depth {args.peel_depth_mm:g} mm.")
    print("M5 deg | M3 rays deg | M3 mm | M4 rays deg | M4 mm")
    for row in rows:
        print(f"{row['motor5_deg']:6.1f} | "
              f"{row['motor3_contour_angle_deg']:5.1f}/{row['motor3_mirror_angle_deg']:5.1f} | "
              f"{row['motor3_target_mm']:6.4f} | "
              f"{row['motor4_contour_angle_deg']:5.1f}/{row['motor4_mirror_angle_deg']:5.1f} | "
              f"{row['motor4_target_mm']:6.4f}")


if __name__ == "__main__":
    main()
