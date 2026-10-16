"""Torque OFFのリーダー関節角をフォロワー位置指令へ変換する。"""

from pathlib import Path

import rclpy
import yaml
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool


class LeaderFollowerMapper(Node):
    """方向・倍率・固定オフセットとクラッチオフセットを適用する。"""

    def __init__(self) -> None:
        super().__init__("leader_follower_mapper")
        self.declare_parameter("mapping_file", "")
        self.declare_parameter("leader_state_topic", "/leader/joint_states")
        self.declare_parameter("follower_state_topic", "/follower/joint_states")
        self.declare_parameter("output_topic", "/follower/commands/leader")
        self.declare_parameter("deadman_topic", "/leader/deadman")
        self.declare_parameter("require_deadman", True)
        self.declare_parameter("smoothing_alpha", 0.35)

        mapping_file = str(self.get_parameter("mapping_file").value)
        if not mapping_file:
            raise RuntimeError("mapping_fileパラメータを指定してください")
        with Path(mapping_file).open("r", encoding="utf-8") as stream:
            raw = yaml.safe_load(stream) or {}
        self._mapping = raw.get("joints", {})
        if not self._mapping:
            raise RuntimeError("leader_to_follower設定にjointsがありません")

        self._follower_position: dict[str, float] = {}
        self._clutch_offset: dict[str, float] = {}
        self._last_output: dict[str, float] = {}
        self._deadman = not bool(self.get_parameter("require_deadman").value)
        self._previous_deadman = False
        self._leader_position: dict[str, float] = {}

        self._publisher = self.create_publisher(
            JointState, str(self.get_parameter("output_topic").value), 10
        )
        self.create_subscription(
            JointState,
            str(self.get_parameter("leader_state_topic").value),
            self._on_leader,
            10,
        )
        self.create_subscription(
            JointState,
            str(self.get_parameter("follower_state_topic").value),
            self._on_follower,
            10,
        )
        self.create_subscription(
            Bool, str(self.get_parameter("deadman_topic").value), self._on_deadman, 10
        )

    def _on_follower(self, message: JointState) -> None:
        self._follower_position = dict(zip(message.name, message.position, strict=False))

    def _on_deadman(self, message: Bool) -> None:
        self._previous_deadman = self._deadman
        self._deadman = message.data
        if self._deadman and not self._previous_deadman:
            self._capture_clutch_offset()
        if not self._deadman:
            self._clutch_offset.clear()

    def _base_map(self, follower_name: str, leader_positions: dict[str, float]) -> float:
        item = self._mapping[follower_name]
        leader_name = str(item.get("leader", follower_name))
        direction = float(item.get("direction", 1.0))
        scale = float(item.get("scale", 1.0))
        offset = float(item.get("offset", 0.0))
        return direction * scale * leader_positions[leader_name] + offset

    def _capture_clutch_offset(self) -> None:
        """クラッチを押した瞬間の両アーム姿勢差を保持し、急な追従を防ぐ。"""

        if not self._leader_position or not self._follower_position:
            return
        self._clutch_offset = {}
        for follower_name in self._mapping:
            if follower_name not in self._follower_position:
                continue
            mapped = self._base_map(follower_name, self._leader_position)
            self._clutch_offset[follower_name] = self._follower_position[follower_name] - mapped

    def _on_leader(self, message: JointState) -> None:
        self._leader_position = dict(zip(message.name, message.position, strict=False))
        if not self._deadman or not self._follower_position:
            return
        if not self._clutch_offset:
            self._capture_clutch_offset()
        alpha = min(max(float(self.get_parameter("smoothing_alpha").value), 0.0), 1.0)
        output: dict[str, float] = {}
        for follower_name in self._mapping:
            try:
                target = self._base_map(follower_name, self._leader_position)
            except KeyError:
                continue
            target += self._clutch_offset.get(follower_name, 0.0)
            previous = self._last_output.get(
                follower_name, self._follower_position.get(follower_name, target)
            )
            output[follower_name] = alpha * target + (1.0 - alpha) * previous
        self._last_output = output
        command = JointState()
        command.header.stamp = self.get_clock().now().to_msg()
        command.name = list(output)
        command.position = [output[name] for name in command.name]
        self._publisher.publish(command)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = LeaderFollowerMapper()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

