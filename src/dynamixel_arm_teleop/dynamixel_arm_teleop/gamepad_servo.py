"""DualShock 4等のJoy入力をMoveIt Servo指令へ変換する。"""

from __future__ import annotations

import rclpy
from control_msgs.msg import JointJog
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool


class GamepadServo(Node):
    """デッドマンを押している間だけCartesianまたは関節速度を送る。"""

    def __init__(self) -> None:
        super().__init__("gamepad_servo")
        defaults = {
            "joy_topic": "/joy",
            "twist_topic": "/servo_node/delta_twist_cmds",
            "joint_topic": "/servo_node/delta_joint_cmds",
            "deadman_topic": "/leader/deadman",
            "planning_frame": "base_link",
            "deadman_button": 4,
            "mode_button": 3,
            "next_joint_button": 5,
            "previous_joint_button": 0,
            "axis_x": 1,
            "axis_y": 0,
            "axis_z": 4,
            "axis_roll": 3,
            "axis_pitch": 2,
            "axis_yaw": 5,
            "deadzone": 0.12,
            "linear_speed": 0.08,
            "angular_speed": 0.35,
            "joint_speed": 0.40,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self._twist_pub = self.create_publisher(
            TwistStamped, str(self.get_parameter("twist_topic").value), 10
        )
        self._joint_pub = self.create_publisher(
            JointJog, str(self.get_parameter("joint_topic").value), 10
        )
        # 同じL1入力をリーダー追従のクラッチとしても利用できる。
        self._deadman_pub = self.create_publisher(
            Bool, str(self.get_parameter("deadman_topic").value), 10
        )
        self.create_subscription(
            Joy, str(self.get_parameter("joy_topic").value), self._on_joy, 10
        )
        self._cartesian_mode = True
        self._selected_joint = 0
        self._previous_buttons: list[int] = []
        self._deadman_was_pressed = False

    def _button(self, message: Joy, parameter: str) -> bool:
        index = int(self.get_parameter(parameter).value)
        return 0 <= index < len(message.buttons) and bool(message.buttons[index])

    def _rising_edge(self, message: Joy, parameter: str) -> bool:
        index = int(self.get_parameter(parameter).value)
        current = 0 <= index < len(message.buttons) and bool(message.buttons[index])
        previous = index < len(self._previous_buttons) and bool(self._previous_buttons[index])
        return current and not previous

    def _axis(self, message: Joy, parameter: str) -> float:
        index = int(self.get_parameter(parameter).value)
        value = float(message.axes[index]) if 0 <= index < len(message.axes) else 0.0
        deadzone = float(self.get_parameter("deadzone").value)
        return value if abs(value) >= deadzone else 0.0

    def _on_joy(self, message: Joy) -> None:
        """ボタン端点を処理し、デッドマン有効時だけ速度を発行する。"""

        if self._rising_edge(message, "mode_button"):
            self._cartesian_mode = not self._cartesian_mode
            label = "Cartesian" if self._cartesian_mode else "Joint"
            self.get_logger().info(f"操作モード: {label}")
        if self._rising_edge(message, "next_joint_button"):
            self._selected_joint = (self._selected_joint + 1) % 7
        if self._rising_edge(message, "previous_joint_button"):
            self._selected_joint = (self._selected_joint - 1) % 7

        pressed = self._button(message, "deadman_button")
        self._deadman_pub.publish(Bool(data=pressed))
        if pressed:
            if self._cartesian_mode:
                self._publish_twist(message)
            else:
                self._publish_joint(message)
        elif self._deadman_was_pressed:
            self._publish_zero()
        self._deadman_was_pressed = pressed
        self._previous_buttons = list(message.buttons)

    def _publish_twist(self, joy: Joy) -> None:
        linear = float(self.get_parameter("linear_speed").value)
        angular = float(self.get_parameter("angular_speed").value)
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = str(self.get_parameter("planning_frame").value)
        command.twist.linear.x = linear * self._axis(joy, "axis_x")
        command.twist.linear.y = linear * self._axis(joy, "axis_y")
        command.twist.linear.z = linear * self._axis(joy, "axis_z")
        command.twist.angular.x = angular * self._axis(joy, "axis_roll")
        command.twist.angular.y = angular * self._axis(joy, "axis_pitch")
        command.twist.angular.z = angular * self._axis(joy, "axis_yaw")
        self._twist_pub.publish(command)

    def _publish_joint(self, joy: Joy) -> None:
        speed = float(self.get_parameter("joint_speed").value)
        joint_names = [f"joint_{index}" for index in range(1, 7)] + ["gripper_joint"]
        command = JointJog()
        command.header.stamp = self.get_clock().now().to_msg()
        command.joint_names = [joint_names[self._selected_joint]]
        command.velocities = [speed * self._axis(joy, "axis_x")]
        self._joint_pub.publish(command)

    def _publish_zero(self) -> None:
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = str(self.get_parameter("planning_frame").value)
        self._twist_pub.publish(command)
        joint = JointJog()
        joint.header.stamp = command.header.stamp
        joint.joint_names = ["joint_1"]
        joint.velocities = [0.0]
        self._joint_pub.publish(joint)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = GamepadServo()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
