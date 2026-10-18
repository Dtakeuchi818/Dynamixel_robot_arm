"""Observe keyboard commands and diagnostic Servo output; never publish commands."""

import argparse
from collections import Counter
import json
import time

import rclpy
from control_msgs.msg import JointJog
from moveit_msgs.msg import ServoStatus
from trajectory_msgs.msg import JointTrajectory


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=12.0)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("passive_servo_trace")
    inputs = Counter()
    statuses = Counter()
    groups = {}
    active = ["idle", 0.0]

    def on_input(message):
        for name, velocity in zip(message.joint_names, message.velocities):
            label = f"{name}:{velocity:+.3f}"
            inputs[label] += 1
            if velocity != 0.0:
                active[:] = [label, time.monotonic()]

    def on_trajectory(message):
        label = active[0] if time.monotonic() - active[1] < 0.25 else "idle"
        group = groups.setdefault(label, {"messages": 0, "joints": {}})
        group["messages"] += 1
        for index, name in enumerate(message.joint_names):
            values = group["joints"].setdefault(name, {
                "min_velocity": 0.0, "max_velocity": 0.0,
                "min_position": None, "max_position": None,
            })
            for point in message.points:
                if index < len(point.velocities):
                    values["min_velocity"] = min(values["min_velocity"], point.velocities[index])
                    values["max_velocity"] = max(values["max_velocity"], point.velocities[index])
                if index < len(point.positions):
                    q = point.positions[index]
                    values["min_position"] = q if values["min_position"] is None else min(values["min_position"], q)
                    values["max_position"] = q if values["max_position"] is None else max(values["max_position"], q)

    subscriptions = [
        node.create_subscription(JointJog, "/servo_node/delta_joint_cmds", on_input, 100),
        node.create_subscription(JointTrajectory, "/servo_check/joint_trajectory", on_trajectory, 100),
        node.create_subscription(ServoStatus, "/servo_node/status",
                                 lambda msg: statuses.update([f"{msg.code}: {msg.message}"]), 100),
    ]
    try:
        # Allow DDS discovery before asking for input.
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        print("受信専用の記録を開始。診断用Servoのまま、Jointモード・関節2で +、2秒待って - を短く押してください。", flush=True)
        inputs.clear(); statuses.clear(); groups.clear()
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        print("input_counts:", json.dumps(dict(inputs), ensure_ascii=False))
        print("status_counts:", json.dumps(dict(statuses), ensure_ascii=False))
        for label, group in groups.items():
            print(f"input={label} trajectory_messages={group['messages']}")
            for name, values in group["joints"].items():
                span = (values["max_position"] - values["min_position"]
                        if values["min_position"] is not None else 0.0)
                print(f"  {name}: velocity=[{values['min_velocity']:.6f}, "
                      f"{values['max_velocity']:.6f}] position_span={span:.6f}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
