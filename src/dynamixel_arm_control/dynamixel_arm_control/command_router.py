"""制御モードに応じて許可された指令だけを実機ドライバへ転送する。"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String, Bool
from time import monotonic


class CommandRouter(Node):
    """軌道実行中だけコントローラ出力を許可する。"""

    SOURCE_MODES = {"commands/ros2_control": "TRAJECTORY", "commands/gripper": "TRAJECTORY"}

    def __init__(self) -> None:
        super().__init__("command_router")
        self.declare_parameter("output_topic", "hardware/joint_commands")
        self.declare_parameter("state_topic", "joint_states")
        self._mode = "DISABLED"
        self._enabled_at = -1.0
        self.create_subscription(Bool, "trajectory_enable", self._on_enable, 1)
        self.create_timer(0.05, self._watch_gate)
        self._latest_state: JointState | None = None
        self._output = self.create_publisher(
            JointState, str(self.get_parameter("output_topic").value), 10
        )
        # mode_manager起動後から参加しても最後のモードを必ず受け取る。
        mode_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "control_mode", self._on_mode, mode_qos)
        self.create_subscription(
            JointState, str(self.get_parameter("state_topic").value), self._on_state, 10
        )
        self._source_subscriptions = []
        for topic in self.SOURCE_MODES:
            subscription = self.create_subscription(
                JointState, topic, lambda message, source=topic: self._on_command(source, message), 10
            )
            self._source_subscriptions.append(subscription)

    def _on_enable(self, message):
        self._enabled_at = monotonic() if message.data else -1.0

    def _watch_gate(self):
        if self._mode == "TRAJECTORY" and monotonic()-self._enabled_at > .3:
            if self._latest_state is not None:
                hold = JointState()
                hold.name = [n for n in self._latest_state.name if n != 'gripper_joint']
                positions = dict(zip(self._latest_state.name, self._latest_state.position))
                hold.position = [positions[n] for n in hold.name]
                self._output.publish(hold)

    def _on_mode(self, message: String) -> None:
        previous = self._mode
        self._mode = message.data
        if self._mode in {"HOLD", "FAULT", "DISABLED"} and previous != self._mode and self._latest_state is not None:
            hold = JointState()
            hold.header.stamp = self.get_clock().now().to_msg()
            hold.name = list(self._latest_state.name)
            hold.position = list(self._latest_state.position)
            if self._mode == 'HOLD':
                pairs = [(n, q) for n, q in zip(hold.name, hold.position) if n != 'gripper_joint']
                hold.name = [n for n, _ in pairs]
                hold.position = [q for _, q in pairs]
            self._output.publish(hold)

    def _on_state(self, message: JointState) -> None:
        self._latest_state = message

    def _on_command(self, source: str, message: JointState) -> None:
        allowed = self.SOURCE_MODES[source]
        if isinstance(allowed, set):
            accepted = self._mode in allowed
        else:
            accepted = self._mode == allowed
        if not accepted or monotonic()-self._enabled_at > .3:
            return
        # グリッパ経路とアーム経路の担当軸を明示する。
        allowed_names = {'gripper_joint'} if source == 'commands/gripper' else {f'joint_{i}' for i in range(1, 7)}
        pairs = [(n,q) for n,q in zip(message.name,message.position) if n in allowed_names]
        if not pairs:
            return
        message.name = [n for n,q in pairs]
        message.position = [q for n,q in pairs]
        message.velocity = []
        message.effort = []
        message.header.stamp = self.get_clock().now().to_msg()
        self._output.publish(message)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = CommandRouter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
