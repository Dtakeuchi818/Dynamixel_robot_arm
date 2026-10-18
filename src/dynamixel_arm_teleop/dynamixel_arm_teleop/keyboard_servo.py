"""キーボード入力をMoveIt ServoのTwist/JointJogへ変換する。"""

from __future__ import annotations

import os
import select
import sys
from time import monotonic

import rclpy
from control_msgs.msg import JointJog
from geometry_msgs.msg import TwistStamped
from moveit_msgs.srv import ServoCommandType
from rclpy.node import Node


HELP = """
キーボード操作
  W/S: X移動    A/D: Y移動    R/F: Z移動
  U/O: Roll     I/K: Pitch    J/L: Yaw
  M: Cartesian/Joint切替      Space: 停止      Q: 終了
  Jointモードでは1～6で関節を選び、+/-で正逆方向へ動かします。
"""


class KeyboardReader:
    """WindowsとPOSIXの両方で非ブロッキング1文字入力を読む。"""

    def __init__(self) -> None:
        self._old_settings = None
        if os.name != "nt" and sys.stdin.isatty():
            import termios
            import tty
            self._termios = termios
            self._old_settings = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())

    def read(self) -> str | None:
        if os.name == "nt":
            import msvcrt
            return msvcrt.getwch() if msvcrt.kbhit() else None
        # TextIOWrapper.read(1)は後続文字まで先読みする。selectはその内部
        # バッファを見ないため、関節選択や符号が遅れて処理されてしまう。
        descriptor = sys.stdin.fileno()
        readable, _, _ = select.select([descriptor], [], [], 0.0)
        return os.read(descriptor, 1).decode("ascii", errors="ignore") if readable else None

    def close(self) -> None:
        if self._old_settings is not None:
            self._termios.tcsetattr(sys.stdin, self._termios.TCSADRAIN, self._old_settings)


class KeyboardServo(Node):
    """短い入力指令を発行し、入力が止まればゼロ指令へ戻す。"""

    def __init__(self) -> None:
        super().__init__("keyboard_servo")
        self.declare_parameter("planning_frame", "base_link")
        self.declare_parameter("linear_speed", 0.04)
        self.declare_parameter("angular_speed", 0.25)
        self.declare_parameter("joint_speed", 0.25)
        self.declare_parameter("command_timeout_sec", 0.15)
        self.declare_parameter("twist_topic", "/servo_node/delta_twist_cmds")
        self.declare_parameter("joint_topic", "/servo_node/delta_joint_cmds")
        self.declare_parameter("command_type_service", "/servo_node/switch_command_type")
        self._command_type_client = self.create_client(
            ServoCommandType, str(self.get_parameter("command_type_service").value)
        )
        self._command_type_future = None
        self._command_type_requested_at = 0.0
        self._requested_mode = None
        self._confirmed_mode = None
        self._twist_pub = self.create_publisher(
            TwistStamped, str(self.get_parameter("twist_topic").value), 10
        )
        self._joint_pub = self.create_publisher(
            JointJog, str(self.get_parameter("joint_topic").value), 10
        )
        self._reader = KeyboardReader()
        self._mode = "cartesian"
        self._selected_joint = 1
        self._last_input = monotonic()
        self._sent_stop = True
        self._motion_key = None
        self.create_timer(0.02, self._poll)
        self.create_timer(0.5, self._sync_command_type)
        print(HELP, flush=True)

    def _sync_command_type(self) -> None:
        """Servoの再起動後も入力形式を再設定し、応答後に指令を許可する。"""
        if not self._command_type_client.service_is_ready():
            self._confirmed_mode = None
            if self._command_type_future is not None:
                self._command_type_client.remove_pending_request(self._command_type_future)
                self._command_type_future = None
            return
        if self._command_type_future is not None:
            if not self._command_type_future.done():
                if monotonic() - self._command_type_requested_at < 2.0:
                    return
                self._command_type_client.remove_pending_request(self._command_type_future)
                self._command_type_future = None
                self._confirmed_mode = None
                return
            try:
                response = self._command_type_future.result()
                if response.success and self._requested_mode == self._mode:
                    if self._confirmed_mode != self._mode:
                        self.get_logger().info(f"Servo入力形式を設定しました: {self._mode}")
                    self._confirmed_mode = self._mode
                else:
                    self._confirmed_mode = None
            except Exception as exc:
                self._confirmed_mode = None
                self.get_logger().warning(f"Servo入力形式の設定に失敗: {exc}")
            self._command_type_future = None
        # 短い再起動ではサービス消失を検知できないため、確認後も定期的に再設定する。
        request = ServoCommandType.Request()
        request.command_type = request.TWIST if self._mode == "cartesian" else request.JOINT_JOG
        self._requested_mode = self._mode
        self._command_type_requested_at = monotonic()
        self._command_type_future = self._command_type_client.call_async(request)

    def _poll(self) -> None:
        key = self._reader.read()
        if key:
            self._handle_key(key.lower())
        timeout = float(self.get_parameter("command_timeout_sec").value)
        if self._motion_key is not None and monotonic() - self._last_input <= timeout:
            if self._confirmed_mode == self._mode:
                if self._mode == "joint":
                    self._publish_joint(-1.0 if self._motion_key == "-" else 1.0)
                else:
                    self._publish_twist(self._motion_key)
        elif not self._sent_stop:
            self._publish_zero()
            self._sent_stop = True

    def _handle_key(self, key: str) -> None:
        if key == "q":
            self._publish_zero()
            rclpy.shutdown()
            return
        if key == "m":
            self._publish_zero()
            self._mode = "joint" if self._mode == "cartesian" else "cartesian"
            self._confirmed_mode = None
            self._sync_command_type()
            self.get_logger().info(f"操作モード: {self._mode}")
            return
        if key == " ":
            self._publish_zero()
            return
        if key in "123456":
            self._publish_zero()
            self._selected_joint = int(key)
            self.get_logger().info(f"選択関節: joint_{self._selected_joint}")
            return
        if self._confirmed_mode != self._mode:
            return
        if self._mode == "joint":
            if key in {"+", "=", "-"}:
                self._motion_key = key
                self._last_input = monotonic()
                self._sent_stop = False
            return
        if key in "wsadrfuoikjl":
            self._motion_key = key
            self._last_input = monotonic()
            self._sent_stop = False

    def _publish_twist(self, key: str) -> None:
        linear = float(self.get_parameter("linear_speed").value)
        angular = float(self.get_parameter("angular_speed").value)
        values = {
            "w": (linear, 0, 0, 0, 0, 0), "s": (-linear, 0, 0, 0, 0, 0),
            "a": (0, linear, 0, 0, 0, 0), "d": (0, -linear, 0, 0, 0, 0),
            "r": (0, 0, linear, 0, 0, 0), "f": (0, 0, -linear, 0, 0, 0),
            "u": (0, 0, 0, angular, 0, 0), "o": (0, 0, 0, -angular, 0, 0),
            "i": (0, 0, 0, 0, angular, 0), "k": (0, 0, 0, 0, -angular, 0),
            "j": (0, 0, 0, 0, 0, angular), "l": (0, 0, 0, 0, 0, -angular),
        }
        if key not in values:
            return
        vx, vy, vz, wx, wy, wz = map(float, values[key])
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = str(self.get_parameter("planning_frame").value)
        message.twist.linear.x, message.twist.linear.y, message.twist.linear.z = vx, vy, vz
        message.twist.angular.x, message.twist.angular.y, message.twist.angular.z = wx, wy, wz
        self._twist_pub.publish(message)

    def _publish_joint(self, direction: float) -> None:
        message = JointJog()
        message.header.stamp = self.get_clock().now().to_msg()
        message.joint_names = [f"joint_{self._selected_joint}"]
        message.velocities = [direction * float(self.get_parameter("joint_speed").value)]
        self._joint_pub.publish(message)

    def _publish_zero(self) -> None:
        self._motion_key = None
        self._sent_stop = True
        if self._mode == "joint":
            self._publish_joint(0.0)
            return
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = str(self.get_parameter("planning_frame").value)
        self._twist_pub.publish(message)

    def destroy_node(self) -> bool:
        self._reader.close()
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = KeyboardServo()
    try:
        rclpy.spin(node)
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

