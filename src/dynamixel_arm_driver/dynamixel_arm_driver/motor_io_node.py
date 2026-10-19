"""Dynamixelバスを所有し、ROSトピックと実機を接続するノード。"""

from __future__ import annotations

import math
import signal
import threading
from time import monotonic

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState as JointStateMsg

from dynamixel_arm_core import DynamixelBus, load_arm_config
from dynamixel_arm_core.exceptions import DynamixelArmError, SafetyViolationError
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
        self.declare_parameter("require_read_only", False)
        self.declare_parameter("torque_off_on_shutdown", True)

        config_file = str(self.get_parameter("config_file").value)
        if not config_file:
            raise RuntimeError("config_fileパラメータを指定してください")
        self.config = load_arm_config(config_file)
        if self.get_parameter("require_read_only").value and not self.config.read_only:
            raise RuntimeError("教示起動にはread_only=trueが必須です。Torque ONを拒否します")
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
        self._environment_updated_at = None
        self._control_status = {}
        self._control_status_error = ""
        self._control_status_index = 0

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

        rate = float(self.get_parameter("update_rate_hz").value)
        if rate <= 0.0:
            raise RuntimeError("update_rate_hzは正値にしてください")
        try:
            self._connect_safely()
        except BaseException:
            self.destroy_node()
            raise
        self._timer = self.create_timer(1.0 / rate, self._update)
        # 制御診断の4項目を250msずつずらし、各項目は1秒周期で更新する。
        self._control_status_timer = self.create_timer(0.25, self._read_control_status)
        self._diagnostic_timer = self.create_timer(1.0, self._publish_diagnostics)

    def _connect_safely(self) -> None:
        """現在姿勢を目標値へ設定してからTorqueを有効化し、急動作を防ぐ。"""

        self.bus.connect()
        if self.config.read_only:
            self.bus.set_torque(False)
            self.get_logger().info(f"{self.config.name}: 読取専用・Torque OFFで接続しました")
            return
        # Watchdog=-1ではGoal Positionが書込み禁止。古い目標を再開しないよう
        # Torque OFF → Watchdog解除 → 現在角を目標へ設定、の順を守る。
        self.bus.set_torque(False)
        self.bus.clear_watchdog()
        snapshot = self.bus.read_snapshot()
        self._last_snapshot = snapshot
        for joint in self.config.joints:
            position = snapshot.joints[joint.name].position
            if not math.isfinite(position) or not joint.lower_limit <= position <= joint.upper_limit:
                raise SafetyViolationError(
                    f"{joint.name}: 起動時角度 {position:.6f} rad が設定範囲 "
                    f"[{joint.lower_limit:.6f}, {joint.upper_limit:.6f}] 外です。"
                    "現在姿勢を変更せずTorque OFFで起動を拒否します"
                )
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
                refresh_environment = (self._environment_updated_at is None or
                                       monotonic() - self._environment_updated_at >= 1.0)
                snapshot = self.bus.read_snapshot(refresh_environment=refresh_environment)
                if refresh_environment:
                    self._environment_updated_at = monotonic()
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

    def _read_control_status(self) -> None:
        """1回のコールバックで1項目だけ通信し、診断配信はキャッシュを使う。"""
        fields = ("bus_watchdog_raw", "torque_enable_actual",
                  "operating_mode", "goal_position_raw")
        field = fields[self._control_status_index]
        try:
            with self._lock:
                values = self.bus.read_control_status(fields=(field,))
                for name, item in values.items():
                    self._control_status.setdefault(name, {}).update(item)
            # 失敗した項目は次回再試行し、成功するまでエラーを保持する。
            self._control_status_error = ""
            self._control_status_index = (self._control_status_index + 1) % len(fields)
        except DynamixelArmError as exc:
            self._control_status_error = f"制御レジスタ読戻し失敗: {exc}"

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
        for name, values in self._control_status.items():
            status.values.extend(
                KeyValue(key=f"{name}.{key}", value=str(value))
                for key, value in values.items()
            )
        watchdog_errors = [
            name for name, values in self._control_status.items()
            if values.get("bus_watchdog_raw") == 255
        ]
        if self._control_status_error:
            status.level = DiagnosticStatus.ERROR
            status.message = self._control_status_error
        if watchdog_errors:
            status.level = DiagnosticStatus.ERROR
            status.message = "Bus Watchdog timeout（位置指令書込み禁止）: " + ", ".join(watchdog_errors)
        self._diagnostic_pub.publish(array)

    def destroy_node(self) -> bool:
        """設定に従ってTorqueを切り、安全にポートを閉じる。"""

        for timer_name in ("_timer", "_control_status_timer", "_diagnostic_timer"):
            timer = getattr(self, timer_name, None)
            if timer is not None:
                timer.cancel()
        with self._lock:
            try:
                if self.bus.connected:
                    if bool(self.get_parameter("torque_off_on_shutdown").value):
                        self.bus.set_torque(False)
                        self._torque_enabled = False
                        self.get_logger().info("終了処理: Torque OFF")
            except DynamixelArmError as exc:
                self.get_logger().error(f"Torque OFFに失敗しました: {exc}")
            finally:
                self.bus.disconnect()
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    # SDK通信をKeyboardInterruptで中断するとis_usingが残るため、
    # シグナルは終了要求だけを記録し、通信完了後にクリーンアップする。
    stop_requested = False

    def request_stop(signum, frame):
        nonlocal stop_requested
        stop_requested = True

    previous_handlers = {
        sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)
    }
    node = None
    try:
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        node = MotorIoNode()
        while rclpy.ok() and not stop_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    except ExternalShutdownException:
        pass
    finally:
        try:
            if node is not None:
                node.destroy_node()
        finally:
            rclpy.try_shutdown()
            for sig, handler in previous_handlers.items():
                signal.signal(sig, handler)
