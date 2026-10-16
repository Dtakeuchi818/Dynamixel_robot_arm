"""Dynamixelバスを所有し、ROSトピックと実機を接続するノード。"""

from __future__ import annotations

import math
import threading
from time import monotonic

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from sensor_msgs.msg import JointState as JointStateMsg

from dynamixel_arm_core import DynamixelBus, load_arm_config
from dynamixel_arm_core.exceptions import DynamixelArmError
from dynamixel_arm_core.transport import DynamixelSdkTransport, FakeTransport


class MotorIoNode(Node):
    """1本のシリアルバスを排他的に所有する汎用Leader/Followerノード。"""

    def __init__(self) -> None:
        super().__init__("motor_io")
        self.declare_parameter("config_file", "")
        self.declare_parameter("update_rate_hz", 50.0)
        self.declare_parameter("command_topic", "hardware/joint_commands")
        self.declare_parameter("state_topic", "hardware/joint_states")
        self.declare_parameter("applied_command_topic", "applied_joint_command")
        self.declare_parameter("command_timeout_sec", 0.25)
        self.declare_parameter("use_fake_transport", False)
        self.declare_parameter("torque_off_on_shutdown", True)

        config_file = str(self.get_parameter("config_file").value)
        if not config_file:
            raise RuntimeError("config_fileパラメータを指定してください")
        self.config = load_arm_config(config_file)
        use_fake = bool(self.get_parameter("use_fake_transport").value)
        if use_fake:
            transport = FakeTransport([joint.motor_id for joint in self.config.joints])
        else:
            transport = DynamixelSdkTransport(
                self.config.bus.port,
                self.config.bus.baudrate,
                self.config.bus.protocol_version,
            )
        self.bus = DynamixelBus(self.config, transport)
        self._lock = threading.RLock()
        self._last_command_time = monotonic()
        self._last_applied: dict[str, float] = {}
        self._last_snapshot = None
        self._fault_message = ""
        self._torque_enabled = False
        self._timed_out = False

        self._state_pub = self.create_publisher(
            JointStateMsg, str(self.get_parameter("state_topic").value), 10
        )
        self._applied_pub = self.create_publisher(
            JointStateMsg, str(self.get_parameter("applied_command_topic").value), 10
        )
        self._diagnostic_pub = self.create_publisher(DiagnosticArray, "diagnostics", 10)

        if not self.config.read_only:
            self._command_sub = self.create_subscription(
                JointStateMsg,
                str(self.get_parameter("command_topic").value),
                self._on_command,
                10,
            )

        self._connect_safely()
        rate = float(self.get_parameter("update_rate_hz").value)
        if rate <= 0.0:
            raise RuntimeError("update_rate_hzは正値にしてください")
        self._timer = self.create_timer(1.0 / rate, self._update)
        self._diagnostic_timer = self.create_timer(1.0, self._publish_diagnostics)

    def _connect_safely(self) -> None:
        """現在姿勢を目標値へ設定してからTorqueを有効化し、急動作を防ぐ。"""

        self.bus.connect()
        if self.config.read_only:
            self.bus.set_torque(False)
            self.get_logger().info(f"{self.config.name}: 読取専用・Torque OFFで接続しました")
            return
        snapshot = self.bus.read_snapshot()
        self._last_snapshot = snapshot
        self._last_applied = {name: state.position for name, state in snapshot.joints.items()}
        self.bus.write_positions(self._last_applied)
        self.bus.configure_watchdog()
        if self.config.torque_on_activate:
            self.bus.set_torque(True)
            self._torque_enabled = True
        else:
            self.get_logger().warning("安全のためTorque OFFで起動しました")

    def _on_command(self, message: JointStateMsg) -> None:
        """関節名付き位置指令を検証し、変化量を制限して実機へ送る。"""

        if len(message.name) != len(message.position):
            self._fault_message = "関節名と位置指令の要素数が一致しません"
            return
        requested = dict(zip(message.name, message.position, strict=True))
        if not requested or any(not math.isfinite(value) for value in requested.values()):
            self._fault_message = "空または非有限値を含む指令を拒否しました"
            return

        with self._lock:
            limited: dict[str, float] = {}
            for joint in self.config.joints:
                if joint.name not in requested:
                    # 部分指令では未指定軸を最後の目標位置に保持する。
                    if joint.name in self._last_applied:
                        limited[joint.name] = self._last_applied[joint.name]
                    continue
                value = requested[joint.name]
                previous = self._last_applied.get(joint.name, value)
                step = min(joint.max_command_step, joint.velocity_limit / max(
                    float(self.get_parameter("update_rate_hz").value), 1.0
                ))
                limited[joint.name] = min(max(value, previous - step), previous + step)
            try:
                applied = self.bus.write_positions(limited)
                self._last_applied.update(applied)
                self._last_command_time = monotonic()
                self._timed_out = False
                self._fault_message = ""
                self._publish_applied(applied)
            except DynamixelArmError as exc:
                self._fault_message = str(exc)
                self.get_logger().error(self._fault_message)

    def _update(self) -> None:
        """状態を周期取得し、指令途絶時は最後の位置を保持する。"""

        with self._lock:
            try:
                snapshot = self.bus.read_snapshot()
                self._last_snapshot = snapshot
                self._publish_state(snapshot)
                if self.config.read_only:
                    return
                timeout = float(self.get_parameter("command_timeout_sec").value)
                if monotonic() - self._last_command_time > timeout and not self._timed_out:
                    hold = {name: state.position for name, state in snapshot.joints.items()}
                    self._last_applied = self.bus.write_positions(hold)
                    self._timed_out = True
                    self.get_logger().warning("指令が途絶したため現在位置を保持します")
            except DynamixelArmError as exc:
                self._fault_message = str(exc)
                self.get_logger().error(self._fault_message)

    def _publish_state(self, snapshot) -> None:
        message = JointStateMsg()
        message.header.stamp = self.get_clock().now().to_msg()
        for name in self.config.joint_names:
            state = snapshot.joints[name]
            message.name.append(name)
            message.position.append(state.position)
            message.velocity.append(state.velocity)
            message.effort.append(state.effort)
        self._state_pub.publish(message)

    def _publish_applied(self, applied: dict[str, float]) -> None:
        message = JointStateMsg()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(applied)
        message.position = [applied[name] for name in message.name]
        self._applied_pub.publish(message)

    def _publish_diagnostics(self) -> None:
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        status = DiagnosticStatus()
        status.name = f"{self.config.name}/dynamixel_bus"
        status.hardware_id = self.config.bus.port
        status.level = DiagnosticStatus.ERROR if self._fault_message else DiagnosticStatus.OK
        status.message = self._fault_message or "正常"
        status.values = [
            KeyValue(key="role", value=self.config.role),
            KeyValue(key="read_only", value=str(self.config.read_only)),
            KeyValue(key="torque_enabled", value=str(self._torque_enabled)),
            KeyValue(key="command_timed_out", value=str(self._timed_out)),
        ]
        if self._last_snapshot:
            for name, state in self._last_snapshot.joints.items():
                status.values.extend([
                    KeyValue(key=f"{name}.temperature_c", value=f"{state.temperature:.1f}"),
                    KeyValue(key=f"{name}.voltage_v", value=f"{state.voltage:.1f}"),
                    KeyValue(key=f"{name}.current_a", value=f"{state.motor_current:.3f}"),
                    KeyValue(key=f"{name}.hardware_error", value=str(state.hardware_error)),
                ])
        array.status.append(status)
        self._diagnostic_pub.publish(array)

    def destroy_node(self) -> bool:
        """設定に従ってTorqueを切り、安全にポートを閉じる。"""

        try:
            if self.bus.connected:
                if bool(self.get_parameter("torque_off_on_shutdown").value):
                    self.bus.set_torque(False)
                self.bus.disconnect()
        except DynamixelArmError as exc:
            self.get_logger().error(f"終了処理に失敗しました: {exc}")
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = MotorIoNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

