"""最終モータ指令を速度制限付きの模擬関節状態へ変換するROS 2ノード。"""

from __future__ import annotations

import math
import threading
from time import monotonic

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import JointState

from dynamixel_arm_core import load_arm_config


class JointCommandSimulator(Node):
    """Dynamixelを接続せず、位置指令へ追従する簡易関節シミュレータ。

    実機ドライバと同じトピックを使用するため、CommandRouterより上の経路を
    変更せずに軌道実行とTF生成を確認できる。
    動力学、重力、摩擦、バックラッシュ、衝突反力は再現しない。
    """

    def __init__(self) -> None:
        super().__init__("joint_command_simulator")
        self.declare_parameter("config_file", "")
        self.declare_parameter("update_rate_hz", 50.0)
        self.declare_parameter("speed_scale", 1.0)
        self.declare_parameter("max_time_step_sec", 0.1)
        self.declare_parameter("command_topic", "hardware/joint_commands")
        self.declare_parameter("state_topic", "hardware/joint_states")
        self.declare_parameter("applied_command_topic", "applied_joint_command")

        config_file = str(self.get_parameter("config_file").value)
        if not config_file:
            raise RuntimeError("config_fileパラメータを指定してください")
        self.config = load_arm_config(config_file)
        standard_names = [f"joint_{index}" for index in range(1, 7)] + ["gripper_joint"]
        if list(self.config.joint_names) == standard_names:
            # 全軸0 radは直線状の特異姿勢になりやすいため、可視化しやすい姿勢を使う。
            default_initial_positions = [0.0, -0.3, 0.8, 0.0, -0.3, 0.0, 0.0]
        else:
            default_initial_positions = [0.0 for _ in self.config.joints]
        self.declare_parameter("initial_positions", default_initial_positions)

        update_rate = float(self.get_parameter("update_rate_hz").value)
        speed_scale = float(self.get_parameter("speed_scale").value)
        max_time_step = float(self.get_parameter("max_time_step_sec").value)
        initial_positions = [
            float(value) for value in self.get_parameter("initial_positions").value
        ]
        if update_rate <= 0.0:
            raise RuntimeError("update_rate_hzは正値にしてください")
        if speed_scale <= 0.0:
            raise RuntimeError("speed_scaleは正値にしてください")
        if max_time_step <= 0.0:
            raise RuntimeError("max_time_step_secは正値にしてください")
        if len(initial_positions) != len(self.config.joints):
            raise RuntimeError(
                "initial_positionsは設定ファイルの関節数と同じ要素数にしてください"
            )
        if any(not math.isfinite(value) for value in initial_positions):
            raise RuntimeError("initial_positionsに非有限値は指定できません")

        self._update_rate = update_rate
        self._speed_scale = speed_scale
        self._max_time_step = max_time_step
        self._joint_by_name = {joint.name: joint for joint in self.config.joints}

        # 指定した初期姿勢も実機設定と同じ関節範囲へ制限する。
        self._position = {
            joint.name: min(
                max(initial_positions[index], joint.lower_limit), joint.upper_limit
            )
            for index, joint in enumerate(self.config.joints)
        }
        self._target = dict(self._position)
        self._velocity = {joint.name: 0.0 for joint in self.config.joints}
        self._last_update_time = monotonic()
        self._lock = threading.RLock()

        self._state_pub = self.create_publisher(
            JointState, str(self.get_parameter("state_topic").value), 10
        )
        self._applied_pub = self.create_publisher(
            JointState, str(self.get_parameter("applied_command_topic").value), 10
        )
        self.create_subscription(
            JointState,
            str(self.get_parameter("command_topic").value),
            self._on_command,
            10,
        )
        self.create_timer(1.0 / self._update_rate, self._update)

        self.get_logger().info(
            f"{self.config.name}: 実機を使わない簡易シミュレータを開始しました "
            f"({self._update_rate:.1f} Hz, speed_scale={self._speed_scale:.2f})"
        )

    @staticmethod
    def _limit_step(delta: float, max_step: float) -> float:
        """目標との差分を1周期で移動可能な範囲へ制限する。"""

        return min(max(delta, -max_step), max_step)

    def _on_command(self, message: JointState) -> None:
        """最終位置指令を検証し、関節範囲内の新しい目標として保存する。"""

        if len(message.name) != len(message.position):
            self.get_logger().error("関節名と位置指令の要素数が一致しません")
            return
        if not message.name:
            self.get_logger().warning("空の位置指令を無視しました")
            return
        if len(set(message.name)) != len(message.name):
            self.get_logger().error("位置指令に重複した関節名があります")
            return

        requested = dict(zip(message.name, message.position, strict=True))
        unknown = set(requested) - set(self._joint_by_name)
        if unknown:
            self.get_logger().error(f"未定義の関節名を含む指令です: {sorted(unknown)}")
            return
        if any(not math.isfinite(float(value)) for value in requested.values()):
            self.get_logger().error("非有限値を含む位置指令を無視しました")
            return

        with self._lock:
            for name, requested_position in requested.items():
                joint = self._joint_by_name[name]
                self._target[name] = min(
                    max(float(requested_position), joint.lower_limit), joint.upper_limit
                )
            self._publish_applied_command()

    def _update(self) -> None:
        """各関節を速度上限の範囲で目標へ近づけ、模擬状態を発行する。"""

        now = monotonic()
        elapsed = min(max(now - self._last_update_time, 0.0), self._max_time_step)
        self._last_update_time = now
        if elapsed <= 0.0:
            return

        with self._lock:
            for joint in self.config.joints:
                name = joint.name
                delta = self._target[name] - self._position[name]
                max_step = joint.velocity_limit * self._speed_scale * elapsed
                step = self._limit_step(delta, max_step)
                self._position[name] += step
                self._velocity[name] = step / elapsed
            self._publish_state()

    def _publish_state(self) -> None:
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(self.config.joint_names)
        message.position = [self._position[name] for name in message.name]
        message.velocity = [self._velocity[name] for name in message.name]
        message.effort = [0.0 for _ in message.name]
        self._state_pub.publish(message)

    def _publish_applied_command(self) -> None:
        """関節範囲を適用した全関節の目標値を可視化・記録用に発行する。"""

        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(self.config.joint_names)
        message.position = [self._target[name] for name in message.name]
        self._applied_pub.publish(message)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = JointCommandSimulator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
