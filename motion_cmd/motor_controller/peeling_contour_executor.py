"""Coordinate guarded Motors 3, 4, and 5 through one frozen contour."""

import argparse
import json
import math
import time

from .peeling_contour_plan import (MAX_SWEEP_SPEED_DEG_S, Step3Action,
                              build_step3_actions, fade_speed_boundaries,
                              orbit_speed_region, interpolated_feed)

FINAL_RETURN_SPEED_RPM = 20.0
FINAL_RETURN_SPEED_DEG_S = FINAL_RETURN_SPEED_RPM * 6.0


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--execute", action="store_true", help="Send motor targets; default only previews")
    p.add_argument("--phase", choices=("all", "setup", "peel"), default="all",
                   help="setup checks side 0° or moves to top -90°; peel starts there; all runs both")
    p.add_argument("--orbit-mode", choices=("side", "top"), default="side",
                   help="side grips at 0°; top moves to -90° before gripping")
    p.add_argument("--motor3-center-mm", type=float, default=35.0)
    p.add_argument("--motor4-center-mm", type=float, default=35.0)
    p.add_argument("--motor3-speed-mm-s", type=float, default=40.0)
    p.add_argument("--motor4-speed-mm-s", type=float, default=40.0)
    p.add_argument("--source-inset-mm", type=float, default=3.0)
    p.add_argument("--peel-depth-mm", type=float, default=0.0)
    p.add_argument("--motor3-offset-mm", type=float, default=0.0)
    p.add_argument("--motor4-offset-mm", type=float, default=0.0)
    p.add_argument("--motor3-top-bottom-offset-mm", "--motor3-initial-grip-offset-mm",
                   dest="motor3_initial_grip_offset_mm", type=float, default=0.0,
                   help="Additional Motor 3 feed centered at Motor 5 -90 degrees")
    p.add_argument("--motor4-top-bottom-offset-mm", "--motor4-initial-grip-offset-mm",
                   dest="motor4_initial_grip_offset_mm", type=float, default=0.0,
                   help="Additional Motor 4 feed centered at Motor 5 -90 degrees")
    p.add_argument("--top-bottom-fade-deg", "--initial-grip-fade-deg",
                   dest="initial_grip_fade_deg", type=int, default=5,
                   help="Ramp angle on each side of -90 degrees; 0 applies only at -90 degrees")
    p.add_argument("--initial-grip-hold-s", type=float, default=0.0,
                   help="Optional hold after both slides reach the initial grip (0..30 s)")
    p.add_argument("--contour-timeout-s", type=float, default=10.0)
    p.add_argument("--contour-file", help="JSON file containing one previously captured 72-ray contour")
    p.add_argument("--waypoint-timeout-s", type=float, default=15.0)
    p.add_argument("--sweep-speed-deg-s", type=float, default=10.0,
                   help="Continuous Motor 5 peel speed (1..150 deg/s)")
    p.add_argument("--fade-sweep-speed-deg-s", type=float, default=5.0,
                   help="Motor 5 speed near the -90 degree top/bottom offset (1..normal speed)")
    p.add_argument("--contour-lag-limit-mm", type=float, default=5.0,
                   help="Maximum measured Motor 3/4 tracking error during sweep (0.1..10 mm)")
    return p


def main():
    args = parser().parse_args()
    if args.contour_timeout_s <= 0 or args.waypoint_timeout_s <= 0:
        raise SystemExit("Timeouts must be positive")
    if not 1.0 <= args.sweep_speed_deg_s <= MAX_SWEEP_SPEED_DEG_S:
        raise SystemExit(f"--sweep-speed-deg-s must be within 1..{MAX_SWEEP_SPEED_DEG_S:g}")
    if not all(math.isfinite(speed) and 0.1 <= speed <= 40.0
               for speed in (args.motor3_speed_mm_s, args.motor4_speed_mm_s)):
        raise SystemExit("--motor3/4-speed-mm-s must be within 0.1..40 mm/s")
    if not math.isfinite(args.fade_sweep_speed_deg_s) or not 1.0 <= args.fade_sweep_speed_deg_s <= args.sweep_speed_deg_s:
        raise SystemExit("--fade-sweep-speed-deg-s must be within 1..normal sweep speed")
    if not math.isfinite(args.contour_lag_limit_mm) or not 0.1 <= args.contour_lag_limit_mm <= 10.0:
        raise SystemExit("--contour-lag-limit-mm must be within 0.1..10 mm")
    if not math.isfinite(args.initial_grip_hold_s) or not 0.0 <= args.initial_grip_hold_s <= 30.0:
        raise SystemExit("--initial-grip-hold-s must be within 0..30 seconds")

    import rclpy
    from control_msgs.msg import DynamicJointState
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float32MultiArray, Float64

    class Coordinator(Node):
        def __init__(self):
            super().__init__("peeling_contour_executor")
            self.contour = None
            self.zero_rad = None
            self.motor5_min_deg = None
            self.positions = {}
            self.statuses = {}
            self.feedback_at = 0.0
            self.motor4_at = 0.0
            self.create_subscription(Float32MultiArray, "/yuzu/contour_point_offsets", self.on_contour, 10)
            self.create_subscription(Float64, "/yuzu/motor5/zero_position_rad", self.on_zero,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_subscription(Float64, "/yuzu/motor5/min_angle_deg", self.on_motor5_min,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_subscription(DynamicJointState, "/dynamic_joint_states", self.on_feedback, 10)
            self.create_subscription(JointState, "/joint_states", self.on_joint, 10)
            self.pubs = {motor: self.create_publisher(Float64, topic, 10) for motor, topic in (
                (3, "/yuzu/motor3/target_position_mm"),
                (4, "/yuzu/motor4/target_position_mm"),
                (5, "/yuzu/motor5/target_position_deg"))}
            self.speed_pub = self.create_publisher(Float64, "/yuzu/motor5/max_velocity_deg_s", 10)
            self.slide_speed_pubs = {
                3: self.create_publisher(Float64, "/yuzu/motor3/max_velocity_mm_s", 10),
                4: self.create_publisher(Float64, "/yuzu/motor4/max_velocity_mm_s", 10)}

        def on_contour(self, msg):
            if self.contour is None:
                self.contour = tuple(msg.data)

        def on_zero(self, msg):
            if math.isfinite(msg.data):
                self.zero_rad = msg.data

        def on_motor5_min(self, msg):
            if math.isfinite(msg.data):
                self.motor5_min_deg = msg.data

        def on_feedback(self, msg):
            values = {}
            statuses = {}
            for joint, interfaces in zip(msg.joint_names, msg.interface_values):
                for name, value in zip(interfaces.interface_names, interfaces.values):
                    if joint == "motor7_joint" and name == "motor3_position":
                        values[3] = value * 1000
                    elif joint == "motor7_joint" and name == "motor5_position":
                        values[5] = value
                    elif ((joint == "motor7_joint" and name in ("motor3_status", "motor5_status"))
                          or (joint == "motor4_joint" and name == "motor4_status")):
                        statuses[int(name[5])] = int(value)
            if len(values) == 2 and len(statuses) == 3 and all(math.isfinite(v) for v in values.values()):
                self.positions.update(values)
                self.statuses = statuses
                self.feedback_at = time.monotonic()

        def on_joint(self, msg):
            try:
                value = msg.position[msg.name.index("motor4_joint")]
            except (ValueError, IndexError):
                return
            if math.isfinite(value):
                self.positions[4] = value * 1000
                self.motor4_at = time.monotonic()

        def feedback_ok(self):
            return (time.monotonic() - self.feedback_at < 0.5
                    and time.monotonic() - self.motor4_at < 0.5
                    and len(self.positions) == 3 and len(self.statuses) == 3
                    and all((status & 0x006F) == 0x0027 for status in self.statuses.values())
                    and self.zero_rad is not None)

        def relative_angle(self):
            return math.degrees(self.positions[5] - self.zero_rad)

        def at_target(self, action):
            return (abs(self.positions[3] - action.motor3_mm) <= 0.05
                    and abs(self.positions[4] - action.motor4_mm) <= 0.05
                    and abs(self.relative_angle() - action.motor5_deg) <= 0.1)

    rclpy.init(args=[])
    node = Coordinator()
    motion_started = False
    try:
        if args.phase == "setup":
            actions = (Step3Action("standby" if args.orbit_mode == "side" else "top_setup",
                                   0.0 if args.orbit_mode == "side" else -90.0,
                                   0.0, 0.0, () if args.orbit_mode == "side" else (5,)),)
        else:
            if args.contour_file:
                with open(args.contour_file, encoding="utf-8") as handle:
                    node.contour = tuple(json.load(handle))
            else:
                deadline = time.monotonic() + args.contour_timeout_s
                while node.contour is None and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.1)
            if node.contour is None:
                raise RuntimeError("No /yuzu/contour_point_offsets received")
            actions = build_step3_actions(node.contour, args.motor3_center_mm,
                                          args.motor4_center_mm, args.source_inset_mm,
                                          args.peel_depth_mm, args.motor3_offset_mm,
                                          args.motor4_offset_mm,
                                          args.motor3_initial_grip_offset_mm,
                                          args.motor4_initial_grip_offset_mm,
                                          args.initial_grip_fade_deg, mode=args.orbit_mode)
            print(f"Frozen 72-ray contour; phase {args.phase}; outer-surface feed depth "
                  f"{args.peel_depth_mm:g} mm", flush=True)
        preview_actions = actions[1:] if args.phase == "peel" else actions
        for action in preview_actions:
            print(f"{action.phase:16} M5={action.motor5_deg:+6.1f} deg "
                  f"M3={action.motor3_mm:7.4f} mm M4={action.motor4_mm:7.4f} mm", flush=True)
        if not args.execute:
            print("Preview only; no motor commands sent.", flush=True)
            return

        deadline = time.monotonic() + args.contour_timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            required = (() if args.orbit_mode == "side" else (5,)) if args.phase == "setup" else (3, 4, 5)
            speed_ready = ((args.phase == "setup" and args.orbit_mode == "side") or
                           (node.speed_pub.get_subscription_count() > 0 and
                            (args.phase == "setup" or all(
                                pub.get_subscription_count() > 0
                                for pub in node.slide_speed_pubs.values()))))
            if (node.feedback_ok() and node.motor5_min_deg is not None
                    and all(node.pubs[motor].get_subscription_count() > 0
                                           for motor in required)
                    and speed_ready):
                break
        else:
            raise RuntimeError("Missing fresh enabled motor feedback, runtime zero, or guarded command/speed subscriber; restart the Motor 5 guard with updated code")
        minimum_needed = -100.0 if args.orbit_mode == "side" else -90.0
        if (args.phase != "setup" or args.orbit_mode == "top") and node.motor5_min_deg > minimum_needed:
            raise RuntimeError(f"Motor 5 CCW limit {node.motor5_min_deg:g}° excludes the {minimum_needed:g}° target")
        expected_angle = (-90.0 if args.phase == "peel" and args.orbit_mode == "top"
                          else 0.0)
        if (abs(node.positions[3]) > 0.05 or abs(node.positions[4]) > 0.05
                or abs(node.relative_angle() - expected_angle) > 0.1):
            raise RuntimeError(f"Start requires M3/M4 at 0 mm and M5 at {expected_angle:g}°; got "
                               f"{node.positions[3]:.3f}, {node.positions[4]:.3f} mm, "
                               f"{node.relative_angle():.3f} deg")
        def wait_for_action(index, action):
            action_speed = (FINAL_RETURN_SPEED_DEG_S if action.phase == "return_to_origin"
                            else args.sweep_speed_deg_s)
            travel_s = (abs(action.motor5_deg - node.relative_angle()) / action_speed
                        if 5 in action.command_motors else 0.0)
            for motor, speed in ((3, args.motor3_speed_mm_s), (4, args.motor4_speed_mm_s)):
                if motor in action.command_motors:
                    target_mm = action.motor3_mm if motor == 3 else action.motor4_mm
                    travel_s = max(travel_s, abs(target_mm - node.positions[motor]) / speed)
            deadline = time.monotonic() + max(args.waypoint_timeout_s, travel_s + 8.0)
            settle_s = 0.0 if action.phase == "initial_grip" else 0.3
            stable_at = None
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
                if not node.feedback_ok():
                    raise RuntimeError(f"Feedback stale or drive disabled at action {index}; sequence stopped")
                if node.at_target(action):
                    stable_at = stable_at or time.monotonic()
                    if time.monotonic() - stable_at >= settle_s:
                        return
                else:
                    stable_at = None
            raise RuntimeError(f"Action {index} ({action.phase}) did not settle; sequence stopped")

        initial_actions = actions[:1] if args.phase == "setup" else (
            actions[:2] if args.phase == "all" else actions[1:2])
        for index, action in enumerate(initial_actions, 1):
            if not node.feedback_ok():
                raise RuntimeError("Drive feedback stale or drive not enabled; sequence stopped")
            if action.phase == "top_setup":
                node.speed_pub.publish(Float64(data=args.sweep_speed_deg_s))
                ready_at = time.monotonic() + 0.25
                while time.monotonic() < ready_at:
                    rclpy.spin_once(node, timeout_sec=0.05)
                if not node.feedback_ok():
                    raise RuntimeError("Feedback stale before top-start setup")
            if action.phase == "initial_grip":
                node.speed_pub.publish(Float64(data=args.sweep_speed_deg_s))
                node.slide_speed_pubs[3].publish(Float64(data=args.motor3_speed_mm_s))
                node.slide_speed_pubs[4].publish(Float64(data=args.motor4_speed_mm_s))
                ready_at = time.monotonic() + 0.25
                while time.monotonic() < ready_at:
                    rclpy.spin_once(node, timeout_sec=0.05)
                if not node.feedback_ok():
                    raise RuntimeError("Feedback stale before initial grip")
            for motor in action.command_motors:
                target = {3: action.motor3_mm, 4: action.motor4_mm,
                          5: action.motor5_deg}[motor]
                node.pubs[motor].publish(Float64(data=float(target)))
            motion_started = motion_started or bool(action.command_motors)
            wait_for_action(index, action)
            print(f"Completed {index}/{len(actions)}: {action.phase} M5 {action.motor5_deg:+g} deg", flush=True)

        if args.phase == "setup":
            print(f"Peeler setup complete: Motor 5 at {actions[0].motor5_deg:+g}°, "
                  "slides at 0 mm.", flush=True)
            return

        if args.initial_grip_hold_s:
            grip_action = actions[1]
            hold_until = time.monotonic() + args.initial_grip_hold_s
            while time.monotonic() < hold_until:
                rclpy.spin_once(node, timeout_sec=max(0.0, min(0.05, hold_until - time.monotonic())))
                if not node.feedback_ok() or not node.at_target(grip_action):
                    raise RuntimeError("Initial grip feedback lost during hold; sequence stopped")

        # One continuous M5 target. Follow measured angle with interpolated slide
        # positions; the 0.3° look-ahead compensates for guard and ROS latency.
        if not node.feedback_ok():
            raise RuntimeError("Feedback stale before continuous sweep")
        sweep_start = actions[1].motor5_deg
        sweep_end = actions[-4]
        end_angle = sweep_end.motor5_deg
        sweep_direction = 1.0 if end_angle > sweep_start else -1.0
        speed_region = orbit_speed_region(sweep_start, args.orbit_mode,
                                          args.initial_grip_fade_deg,
                                          args.sweep_speed_deg_s,
                                          args.fade_sweep_speed_deg_s)
        if speed_region == "fade":
            node.speed_pub.publish(Float64(data=args.fade_sweep_speed_deg_s))
            rclpy.spin_once(node, timeout_sec=0.1)
        node.pubs[5].publish(Float64(data=end_angle))
        sweep_started_at = time.monotonic()
        if args.orbit_mode == "side":
            fade_entry, fade_exit = fade_speed_boundaries(args.initial_grip_fade_deg,
                                                           args.sweep_speed_deg_s,
                                                           args.fade_sweep_speed_deg_s)
            slow_degrees = max(0.0, min(0.0, fade_entry) - max(-100.0, fade_exit))
            estimated_sweep_s = ((100.0 - slow_degrees) / args.sweep_speed_deg_s
                                 + slow_degrees / args.fade_sweep_speed_deg_s)
        else:
            slow_degrees = min(100.0, max(5, args.initial_grip_fade_deg))
            estimated_sweep_s = ((100.0 - slow_degrees) / args.sweep_speed_deg_s
                                 + slow_degrees / args.fade_sweep_speed_deg_s)
        deadline = time.monotonic() + max(args.waypoint_timeout_s,
                                          estimated_sweep_s + 8.0)
        stable_at = None
        last_send = 0.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
            if not node.feedback_ok():
                raise RuntimeError("Feedback stale or drive disabled during continuous sweep")
            angle = node.relative_angle()
            if angle < min(sweep_start, end_angle) - 0.5 or angle > max(sweep_start, end_angle) + 0.5:
                raise RuntimeError(f"Motor 5 left sweep bounds at {angle:.2f} deg")
            next_region = orbit_speed_region(angle, args.orbit_mode,
                                              args.initial_grip_fade_deg,
                                              args.sweep_speed_deg_s,
                                              args.fade_sweep_speed_deg_s)
            if next_region != speed_region:
                speed_region = next_region
                selected_speed = (args.fade_sweep_speed_deg_s if speed_region == "fade"
                                  else args.sweep_speed_deg_s)
                node.speed_pub.publish(Float64(data=selected_speed))
                print(f"Motor 5 {speed_region} speed {selected_speed:g} deg/s "
                      f"at {angle:+.2f} deg", flush=True)
            lookahead_angle = angle + sweep_direction * 0.3
            desired = interpolated_feed(actions, max(min(sweep_start, end_angle),
                                                      min(max(sweep_start, end_angle), lookahead_angle)))
            now = time.monotonic()
            if (now - sweep_started_at > 0.5 and
                    (abs(node.positions[3] - desired[0]) > args.contour_lag_limit_mm or
                     abs(node.positions[4] - desired[1]) > args.contour_lag_limit_mm)):
                raise RuntimeError(
                    f"Contour lag at Motor 5 {angle:+.2f} deg: "
                    f"M3 measured {node.positions[3]:.3f}, target {desired[0]:.3f} mm; "
                    f"M4 measured {node.positions[4]:.3f}, target {desired[1]:.3f} mm; "
                    f"allowed error {args.contour_lag_limit_mm:.3f} mm; sweep stopped")
            if now - last_send >= 0.05:
                node.pubs[3].publish(Float64(data=desired[0]))
                node.pubs[4].publish(Float64(data=desired[1]))
                last_send = now
            if abs(angle - end_angle) <= 0.1:
                # At the endpoint command exact final feed targets and wait.
                node.pubs[3].publish(Float64(data=sweep_end.motor3_mm))
                node.pubs[4].publish(Float64(data=sweep_end.motor4_mm))
                if node.at_target(sweep_end):
                    stable_at = stable_at or now
                    if now - stable_at >= 0.3:
                        break
                else:
                    stable_at = None
        else:
            raise RuntimeError("Continuous sweep did not settle; sequence stopped")
        print(f"Completed continuous {sweep_start:g} to {end_angle:g} deg contour sweep", flush=True)

        # The return to release uses the normal sweep speed, even if the
        # offset region extends to the -100° endpoint.
        node.speed_pub.publish(Float64(data=args.sweep_speed_deg_s))
        rclpy.spin_once(node, timeout_sec=0.1)

        for index, action in enumerate(actions[-3:], len(actions) - 2):
            if not node.feedback_ok():
                raise RuntimeError("Drive feedback stale before return/release")
            if action.phase == "return_to_origin":
                node.speed_pub.publish(Float64(data=FINAL_RETURN_SPEED_DEG_S))
                ready_at = time.monotonic() + 0.25
                while time.monotonic() < ready_at:
                    rclpy.spin_once(node, timeout_sec=0.05)
                if not node.feedback_ok():
                    raise RuntimeError("Feedback stale before final return home")
            for motor in action.command_motors:
                target = {3: action.motor3_mm, 4: action.motor4_mm,
                          5: action.motor5_deg}[motor]
                node.pubs[motor].publish(Float64(data=float(target)))
            wait_for_action(index, action)
            print(f"Completed {index}/{len(actions)}: {action.phase}", flush=True)
        node.speed_pub.publish(Float64(data=FINAL_RETURN_SPEED_DEG_S))
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=0.02)
        print("Step 3 complete: released at -90°, slides at 0 mm, Motor 5 at origin.", flush=True)
    except (RuntimeError, ValueError, KeyboardInterrupt) as error:
        if motion_started and node.feedback_ok():
            node.pubs[5].publish(Float64(data=max(-180.0, min(180.0, node.relative_angle()))))
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=0.02)
        raise SystemExit(f"Step 3 stopped: {error}") from error
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
