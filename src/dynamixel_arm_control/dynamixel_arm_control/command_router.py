"""制御モードに応じて許可された指令だけを実機ドライバへ転送する。"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String


class CommandRouter(Node):
    """MoveIt、Leader、LeRobot、Replay間の指令競合を防止する。"""

    SOURCE_MODES = {
        "commands/leader": "LEADER_FOLLOWER",
        "commands/lerobot": "LEROBOT",
        "commands/replay": "REPLAY",
        "commands/ros2_control": {"MOVEIT_SERVO", "MOVEIT_PLAN"},
        "commands/calibration": "CALIBRATION",
    }

    def __init__(self) -> None:
        super().__init__("command_router")
        self.declare_parameter("output_topic", "hardware/joint_commands")
        self.declare_parameter("state_topic", "joint_states")
        self._mode = "DISABLED"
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

    def _on_mode(self, message: String) -> None:
        previous = self._mode
        self._mode = message.data
        if self._mode == "HOLD" and previous != "HOLD" and self._latest_state is not None:
            hold = JointState()
            hold.header.stamp = self.get_clock().now().to_msg()
            hold.name = list(self._latest_state.name)
            hold.position = list(self._latest_state.position)
            self._output.publish(hold)

    def _on_state(self, message: JointState) -> None:
        self._latest_state = message

    def _on_command(self, source: str, message: JointState) -> None:
        allowed = self.SOURCE_MODES[source]
        if isinstance(allowed, set):
            accepted = self._mode in allowed
        else:
            accepted = self._mode == allowed
        if not accepted:
            return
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
