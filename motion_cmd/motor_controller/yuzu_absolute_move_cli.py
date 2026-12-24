"""Command one guarded slide target and wait for fresh measured completion."""

import argparse
import math
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--motor", type=int, choices=(1, 7), required=True)
    parser.add_argument("--target-mm", type=float, required=True)
    parser.add_argument("--max-mm", type=float, required=True)
    parser.add_argument("--motor1-clearance-mm", type=float, default=150.0)
    args = parser.parse_args()
    if not all(math.isfinite(v) for v in (args.target_mm, args.max_mm, args.motor1_clearance_mm)):
        parser.error("Positions and limits must be finite")
    if not 0 <= args.target_mm <= args.max_mm <= 400:
        parser.error("Target is outside the applied position range")

    import rclpy
    from control_msgs.msg import DynamicJointState
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64

    class Client(Node):
        def __init__(self):
            super().__init__(f"yuzu_motor{args.motor}_sequence_move")
            self.positions = {}
            self.position_times = {}
            self.enabled = False
            self.status_time = 0.0
            self.pub = self.create_publisher(Float64, f"/yuzu/motor{args.motor}/target_position_mm", 10)
            self.create_subscription(JointState, "/joint_states", self.on_joint, 10)
            self.create_subscription(DynamicJointState, "/dynamic_joint_states", self.on_dynamic, 10)

        def on_joint(self, msg):
            for motor, joint in ((1, "motor1_motor2"), (7, "motor7_joint")):
                try:
                    value = msg.position[msg.name.index(joint)]
                except (ValueError, IndexError):
                    continue
                if math.isfinite(value):
                    self.positions[motor] = value * 1000.0
                    self.position_times[motor] = time.monotonic()

        def on_dynamic(self, msg):
            joint_name = "motor1_motor2" if args.motor == 1 else "motor7_joint"
            try:
                interfaces = msg.interface_values[msg.joint_names.index(joint_name)]
                value = interfaces.values[interfaces.interface_names.index(f"motor{args.motor}_status")]
            except (ValueError, IndexError):
                return
            if math.isfinite(value):
                self.enabled = (int(value) & 0x006F) == 0x0027
                self.status_time = time.monotonic()

        def ready(self):
            now = time.monotonic()
            required = (args.motor, 1) if args.motor == 7 else (1,)
            return (self.enabled and now - self.status_time < 0.5
                    and all(m in self.positions and now - self.position_times[m] < 0.5 for m in required))

    rclpy.init(args=[])
    node = Client()
    try:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and (not node.ready() or node.pub.get_subscription_count() == 0):
            rclpy.spin_once(node, timeout_sec=0.05)
        if not node.ready() or node.pub.get_subscription_count() == 0:
            raise RuntimeError("Guard connection or fresh enabled feedback unavailable")
        if args.motor == 7 and node.positions[1] > args.motor1_clearance_mm + 0.1:
            raise RuntimeError("Motor 1 is outside the Motor 7 clearance range")
        node.pub.publish(Float64(data=args.target_mm))
        settled_since = None
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if not node.ready():
                raise RuntimeError("Position or drive feedback became stale or disabled")
            if args.motor == 7 and node.positions[1] > args.motor1_clearance_mm + 0.1:
                raise RuntimeError("Motor 1 left the Motor 7 clearance range")
            if abs(node.positions[args.motor] - args.target_mm) <= 0.05:
                settled_since = settled_since or time.monotonic()
                if time.monotonic() - settled_since >= 0.3:
                    print(f"Motor {args.motor} reached {node.positions[args.motor]:.4f} mm", flush=True)
                    return
            else:
                settled_since = None
        raise RuntimeError(f"Motor {args.motor} did not reach {args.target_mm:.4f} mm within 30 seconds")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
