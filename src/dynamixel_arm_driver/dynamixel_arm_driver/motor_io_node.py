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
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import JointState as JointStateMsg
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from dynamixel_arm_core.gravity import GravityController
from rclpy.qos import QoSProfile, DurabilityPolicy
from dynamixel_arm_core.gripper import binary

from dynamixel_arm_core import DynamixelBus, ForwardKinematics, load_arm_config
from dynamixel_arm_core.exceptions import DynamixelArmError, SafetyViolationError
from dynamixel_arm_core.control_table import ENCODER_TICKS_PER_REVOLUTION
from dynamixel_arm_core.joint_converter import JointConverter
from dynamixel_arm_core.transport import DynamixelSdkTransport, FakeTransport
from .position_recorder import PositionRecorder, default_position_csv_directory


class MotorIoNode(Node):
    """1本のシリアルバスを排他的に所有する汎用Leader/Followerノード。"""

    def __init__(self) -> None:
        super().__init__("motor_io")
        self.declare_parameter("config_file", "")
        self.declare_parameter("teaching_mode", "off")
        self.declare_parameter("gravity_compensation", False)
        self.declare_parameter("gravity_config_file", "")
        self.declare_parameter("update_rate_hz", 50.0)
        self.declare_parameter("command_topic", "hardware/joint_commands")
        self.declare_parameter("state_topic", "hardware/joint_states")
        self.declare_parameter("applied_command_topic", "applied_joint_command")
        self.declare_parameter("command_timeout_sec", 0.25)
        self.declare_parameter("use_fake_transport", False)
        self.declare_parameter("require_read_only", False)
        self.declare_parameter("torque_off_on_shutdown", True)
        self.declare_parameter("log_raw_commands", False)
        self.declare_parameter("log_raw_states", False)
        self.declare_parameter("record_positions", False)
        self.declare_parameter("plot_positions", True)
        self.declare_parameter("position_csv_directory", default_position_csv_directory())
        self.declare_parameter("robot_description", "")
        self._recorder = None
        self._plot_recorders = []

        config_file = str(self.get_parameter("config_file").value)
        if not config_file:
            raise RuntimeError("config_fileパラメータを指定してください")
        self.config = load_arm_config(config_file)
        description = str(self.get_parameter("robot_description").value)
        self._kinematics = ForwardKinematics(description) if description else None
        self._joint_by_name = {joint.name: joint for joint in self.config.joints}
        self._position_raw_cache = {'tx': {}, 'rx': {}}
        self._tool0_positions = {'tx': None, 'rx': None}
        if self.get_parameter("require_read_only").value and not self.config.read_only:
            raise RuntimeError("教示起動にはread_only=trueが必須です。Torque ONを拒否します")
        self._teaching = str(self.get_parameter('teaching_mode').value)
        if self._teaching not in ('off', 'manual', 'keyboard'):
            raise RuntimeError('teaching_modeはoff/manual/keyboardです')
        if self._teaching == 'keyboard' and (self.config.read_only or self.config.torque_on_activate
                                             or self.config.gripper is None):
            raise RuntimeError('keyboard教示にはread_only=false, torque_on_activate=falseとgripper校正が必要です')
        self._gravity = None
        self._manual_free = False
        self._control_mode = "DISABLED"
        self._teaching_hold = False
        self._gravity_enabled = False
        self._gravity_faulted = False
        gravity_file = str(self.get_parameter('gravity_config_file').value)
        gravity_requested = bool(self.get_parameter('gravity_compensation').value)
        if gravity_file:
            if (self._teaching == 'off' or self.config.read_only or self.config.torque_on_activate
                    or not 20 <= self.config.bus_watchdog_ms <= 200):
                raise RuntimeError('自重補償には教示モード、read_only=false、torque_on_activate=false、bus_watchdog_ms=20..200が必要です')
            self._gravity = GravityController(gravity_file, self.config)
        if gravity_requested and self._gravity is None:
            raise RuntimeError('自重補償ONにはgravity_config_fileが必要です')
        if self._teaching == 'manual' and self.config.torque_on_activate:
            raise RuntimeError('manual教示にはtorque_on_activate=falseが必要です')
        self._gripper_target = None
        self._gripper_closed = 0
        self._gripper_state_pub = self.create_publisher(Bool, 'gripper/is_closed', 10)
        self._gripper_inhibited = True
        if self._teaching == 'off' and not self.config.read_only:
            self.create_subscription(String, 'control_mode', self._on_control_mode,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._teaching_pub = self.create_publisher(JointStateMsg, 'teaching_states', 10)
        if self._teaching == 'keyboard' or (self._teaching == 'off' and self.config.role == 'follower'
                                             and not self.config.read_only and self.config.gripper is not None
                                             and self.config.torque_on_activate):
            self.create_subscription(Bool, 'gripper/closed', self._on_gripper, 10)
        use_fake = bool(self.get_parameter("use_fake_transport").value)
        if use_fake:
            transport = FakeTransport([joint.motor_id for joint in self.config.joints])
            # Fake機器にも電流上限レジスタを用意する。実機の値は変更しない。
            from dynamixel_arm_core.control_table import CURRENT_LIMIT, OPERATING_MODE, PRESENT_POSITION, pack_little_endian
            for joint in self.config.joints:
                transport.write(joint.motor_id, CURRENT_LIMIT.address, pack_little_endian(2047, 2))
                transport.write(joint.motor_id, OPERATING_MODE.address, b'\x03')
                transport.write(joint.motor_id, PRESENT_POSITION.address, pack_little_endian(joint.zero_position_raw, 4))
        else:
            transport = DynamixelSdkTransport(
                self.config.bus.port,
                self.config.bus.baudrate,
                self.config.bus.protocol_version,
            )
        self.bus = DynamixelBus(
            self.config, transport, on_positions_written=self._log_raw_commands,
            on_register_read=self._log_raw_states,
            on_position_event=self._record_position_event,
        )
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

        if not self.config.read_only and self._teaching == "off":
            self._command_sub = self.create_subscription(
                JointStateMsg,
                str(self.get_parameter("command_topic").value),
                self._on_command,
                10,
            )

        rate = float(self.get_parameter("update_rate_hz").value)
        if not math.isfinite(rate) or rate <= 0.0 or (self._gravity is not None and rate < 20):
            raise RuntimeError("update_rate_hzは正の有限値（自重補償時は20Hz以上）にしてください")
        try:
            if self.get_parameter("record_positions").value:
                try:
                    self._start_position_recording(str(self.get_parameter("position_csv_directory").value))
                except Exception as exc:
                    self.get_logger().error(f"位置CSV記録を開始できません: {exc}")
                    self.set_parameters([Parameter("record_positions", value=False)])
            self._connect_safely()
            if gravity_requested:
                self._enable_gravity()
        except BaseException:
            self.destroy_node()
            raise
        self.create_service(SetBool, 'gravity_compensation/enable', self._set_gravity)
        self.create_service(SetBool, 'teaching/hold', self._set_teaching_hold)
        if self.config.role == 'follower' and not self.config.read_only and self._teaching == 'off':
            self.create_service(SetBool, 'hardware/manual_hold', self._set_manual_hold)
        self._timer = self.create_timer(1.0 / rate, self._update)
        # 制御診断の4項目を250msずつずらし、各項目は1秒周期で更新する。
        self._control_status_timer = self.create_timer(0.25, self._read_control_status)
        self._diagnostic_timer = self.create_timer(1.0, self._publish_diagnostics)
        self._recording_timer = self.create_timer(0.25, self._check_recording)
        self.add_on_set_parameters_callback(self._set_recording_parameters)

    def _start_position_recording(self, directory: str, *, plot_positions: bool | None = None) -> None:
        if self._kinematics is None:
            raise ValueError('tool0位置の計算にrobot_descriptionパラメータが必要です')
        missing = set(self._kinematics.joint_names) - set(self._joint_by_name)
        if missing:
            raise ValueError(f'robot_descriptionの関節がDynamixel設定にありません: {sorted(missing)}')
        for event in ('tx', 'rx'):
            self._tool0_positions[event] = self._calculate_tool0(self._position_raw_cache[event])
        if plot_positions is None:
            plot_positions = bool(self.get_parameter("plot_positions").value)
        self._recorder = PositionRecorder(directory, {
            "node": self.get_fully_qualified_name(),
            "config_file": str(self.get_parameter("config_file").value),
            "transport": "FAKE" if self.get_parameter("use_fake_transport").value else "SDK",
            "tool0": {
                "reference_frame": self._kinematics.root_link,
                "target_frame": self._kinematics.target_link,
                "position_unit": "m",
                "model_source": "robot_description",
            },
            "joints": {str(joint.motor_id): joint.name for joint in self.config.joints},
            "position_calibration": {
                str(joint.motor_id): {
                    "zero_position_raw": joint.zero_position_raw,
                    "direction": joint.direction,
                    "gear_ratio": joint.gear_ratio,
                    "ticks_per_revolution": ENCODER_TICKS_PER_REVOLUTION,
                    "degrees_per_tick": joint.direction * 360.0 / (
                        ENCODER_TICKS_PER_REVOLUTION * joint.gear_ratio),
                } for joint in self.config.joints
            },
        }, plot_positions=plot_positions)
        self.get_logger().info(f"位置CSV記録開始: {self._recorder.path.resolve()}")

    def _stop_position_recording(self) -> None:
        recorder = self._recorder
        self._recorder = None
        if recorder is not None:
            recorder.close(wait_for_plot=False)
            self._plot_recorders.append(recorder)
            if recorder.error:
                self.get_logger().error(f"位置CSV記録エラー: {recorder.error}")
            self.get_logger().info(f"位置CSV記録終了: {recorder.path.resolve()}")

    def _finish_position_plots(self, *, wait: bool = False) -> None:
        pending = []
        for recorder in self._plot_recorders:
            if wait:
                recorder.close()
            if not recorder.finished:
                pending.append(recorder)
            elif recorder.plot_error:
                self.get_logger().error(f"位置PNG保存失敗（CSVは保持）: {recorder.plot_error}")
            elif recorder.plot_path is not None:
                self.get_logger().info(f"位置PNG保存完了: {recorder.plot_path.resolve()}")
        self._plot_recorders = pending

    def _set_recording_parameters(self, parameters) -> SetParametersResult:
        requested = {parameter.name: parameter for parameter in parameters}
        if {'gravity_compensation', 'gravity_config_file'} & requested.keys():
            return SetParametersResult(successful=False, reason='自重補償の切替にはgravity_compensation/enableサービスを使ってください')
        if not {"record_positions", "position_csv_directory", "plot_positions"} & requested.keys():
            return SetParametersResult(successful=True)
        for name, expected in (("record_positions", Parameter.Type.BOOL),
                               ("plot_positions", Parameter.Type.BOOL),
                               ("position_csv_directory", Parameter.Type.STRING)):
            if name in requested and requested[name].type_ != expected:
                return SetParametersResult(successful=False, reason=f"{name}: 型が不正です")
        enabled = requested["record_positions"].value if "record_positions" in requested else bool(
            self.get_parameter("record_positions").value)
        directory = requested["position_csv_directory"].value if "position_csv_directory" in requested else str(
            self.get_parameter("position_csv_directory").value)
        plot_positions = requested["plot_positions"].value if "plot_positions" in requested else bool(
            self.get_parameter("plot_positions").value)
        if not directory.strip():
            return SetParametersResult(successful=False, reason="保存先を指定してください")
        with self._lock:
            if self._recorder is not None and enabled and directory != str(
                    self.get_parameter("position_csv_directory").value):
                return SetParametersResult(successful=False, reason="保存先は記録OFF中に変更してください")
            try:
                if enabled and self._recorder is None:
                    self._start_position_recording(directory, plot_positions=plot_positions)
                elif not enabled:
                    self._stop_position_recording()
            except Exception as exc:
                return SetParametersResult(successful=False, reason=f"CSV開始失敗: {exc}")
        return SetParametersResult(successful=True)

    def _calculate_tool0(self, raw_positions) -> tuple[float, float, float] | None:
        if self._kinematics is None:
            return None
        positions = {}
        for name in self._kinematics.joint_names:
            joint = self._joint_by_name[name]
            if joint.motor_id not in raw_positions:
                return None
            positions[name] = JointConverter(joint).position_raw_to_rad(
                raw_positions[joint.motor_id])
        return self._kinematics.position(positions)

    def _record_position_event(self, event, values, started, finished,
                               sequence, command_sequence) -> None:
        if event not in self._position_raw_cache:
            return
        self._position_raw_cache[event].update(values)
        recorder = self._recorder
        if recorder is None:
            return
        try:
            self._tool0_positions[event] = self._calculate_tool0(
                self._position_raw_cache[event])
            recorder.record(event, values, started, finished, sequence, command_sequence,
                            self._tool0_positions['tx'], self._tool0_positions['rx'])
        except Exception as exc:
            recorder.fail(f'tool0 position calculation failed: {exc}')

    def _check_recording(self) -> None:
        if self._recorder is not None and self._recorder.error:
            self.set_parameters([Parameter("record_positions", value=False)])
        self._finish_position_plots()

    def _log_raw_commands(self, values: dict[int, int]) -> None:
        """送信成功したGoal Positionの生値を、必要時のみ標準出力へ表示する。"""
        if self.get_parameter("log_raw_commands").value:
            label = "FAKE" if self.get_parameter("use_fake_transport").value else "SDK"
            entries = ", ".join(f"id={motor_id} raw={raw}" for motor_id, raw in values.items())
            print(f"[{self.get_fully_qualified_name()}] Goal Position TX ({label}): {entries}", flush=True)

    def _log_raw_states(self, register: str, values: dict[int, int]) -> None:
        """受信したPresent Positionの生値だけを表示する。"""
        if register == "present_position_raw" and self.get_parameter("log_raw_states").value:
            label = "FAKE" if self.get_parameter("use_fake_transport").value else "SDK"
            entries = ", ".join(f"id={motor_id} raw={raw}" for motor_id, raw in values.items())
            print(f"[{self.get_fully_qualified_name()}] {register} RX ({label}): {entries}", flush=True)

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
        if getattr(self, '_gravity', None) is not None:
            self.bus.verify_torque(False)
        self.bus.clear_watchdog()
        if self._teaching == 'off' or self._teaching == 'keyboard':
            self.bus.ensure_position_control()
        if self.config.gripper is not None:
            self.bus.configure_gripper()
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
        if self._teaching == 'keyboard':
            self.bus.set_torque(True, names=['gripper_joint'])
            self._torque_enabled = True
        elif self.config.torque_on_activate:
            self.bus.set_torque(True)
            self._torque_enabled = True
        else:
            self.get_logger().warning("安全のためTorque OFFで起動しました")

    def _enable_gravity(self):
        if self._gravity is None:
            raise SafetyViolationError('gravity_config_fileが未設定です')
        if self._gravity_faulted:
            raise SafetyViolationError('補償異常を検出しました。原因を解消してノードを再起動してください')
        if self._gravity_enabled:
            return
        try:
            self.bus.set_torque(False)
            self.bus.verify_torque(False)
            self._torque_enabled = False
            self.bus.clear_watchdog()
            self.bus.configure_gravity_compensation(self._gravity.settings)
            self._gravity.reset()
            snapshot = self.bus.read_snapshot()
            # ここでは状態の検証だけを行い、電流はゼロのままTorque ONする。
            self._gravity.currents(snapshot, .001)
            if self._teaching == 'keyboard':
                self.bus.configure_gripper()
                applied = self.bus.write_positions({'gripper_joint': snapshot.joints['gripper_joint'].position})
                self._last_applied.update(applied)
            self.bus.configure_watchdog()
            names = list(self._gravity.settings)
            if self._teaching == 'keyboard':
                names.append('gripper_joint')
            self.bus.set_torque(True, names=names)
            self.bus.verify_torque(True, names=names)
            self._gravity_updated_at = monotonic()
            self._gravity_enabled = True
            self._torque_enabled = True
            self.get_logger().info('自重補償 ON（電流を徐々に増加）')
        except Exception:
            self._gravity_faulted = True
            self._disable_gravity()
            raise

    def _disable_gravity(self):
        # OFFは即時にトルクを切る。グリッパも停止し、以前の目標を破棄する。
        self._gravity_enabled = False
        self._torque_enabled = False
        self._gripper_target = None
        try:
            self.bus.set_torque(False)
            self.bus.verify_torque(False)
            self.bus.clear_watchdog()
            self.bus.restore_gravity_modes()
        except Exception:
            # 停止失敗時は以後の定期通信も止めてWatchdogを失効させる。
            self._gravity_faulted = True
            raise
        if self._gravity is not None:
            self._gravity.reset()
        self.get_logger().info('自重補償 OFF・全軸Torque OFF')

    def _set_manual_hold(self, request, response):
        """アームだけを解放・現在姿勢で保持。グリッパの目標と通電は維持する。"""
        with self._lock:
            if request.data and self._control_mode not in {'HOLD', 'MANUAL_FREE', 'TORQUE_SWITCHING'}:
                response.message = '待機・手動調整中のみ操作できます'
                return response
            names = [j.name for j in self.config.joints if j.name != 'gripper_joint']
            self._manual_free = True  # 失敗時も外部指令を遮断する。
            try:
                self.bus.set_torque(False, names=names)
                self.bus.verify_torque(False, names=names)
                self._torque_enabled = False
                if request.data:
                    self.bus.clear_watchdog()
                    snapshot = self.bus.read_snapshot()
                    positions = {name: snapshot.joints[name].position for name in names}
                    for joint in self.config.joints:
                        if joint.name in positions:
                            value = positions[joint.name]
                            if not math.isfinite(value) or not joint.lower_limit <= value <= joint.upper_limit:
                                raise SafetyViolationError(f'{joint.name}: 現在角が可動域外です。手で範囲内に戻してください')
                    applied = self.bus.write_positions(positions)
                    self._last_applied.update(applied)
                    self.bus.configure_watchdog()
                    self.bus.set_torque(True, names=names)
                    self.bus.verify_torque(True, names=names)
                    self._last_snapshot = snapshot
                    self._last_command_time = monotonic()
                    self._timed_out = False
                    self._torque_enabled = True
                    self._manual_free = False
                    self._publish_applied(applied)
                self._fault_message = ''
                response.success = True
                response.message = '状態: HOLD（現在姿勢で保持）' if request.data else '状態: MANUAL_FREE（アームを支えて姿勢を変更してください）'
            except Exception as exc:
                self._fault_message = str(exc)
                response.message = str(exc)
                try:
                    self.bus.set_torque(False, names=names)
                    self.bus.verify_torque(False, names=names)
                except Exception as stop_exc:
                    response.message += f'; Torque OFF確認失敗: {stop_exc}'
                self._torque_enabled = False
            return response

    def _set_teaching_hold(self, request, response):
        with self._lock:
            try:
                if self._teaching == 'off' or self.config.read_only:
                    raise SafetyViolationError('姿勢保持には教示モードとread_only=falseが必要です')
                if self._gravity is not None:
                    raise SafetyViolationError('姿勢保持は自重補償設定との併用に対応していません')
                if request.data == self._teaching_hold:
                    response.success = True
                    return response
                if request.data:
                    self.bus.set_torque(False)
                    self.bus.verify_torque(False)
                    self._gravity_enabled = False
                    self.bus.clear_watchdog()
                    self.bus.ensure_position_control()
                    if self.config.gripper is not None:
                        self.bus.configure_gripper()
                    snapshot = self.bus.read_snapshot()
                    positions = {name: state.position for name, state in snapshot.joints.items()}
                    for joint in self.config.joints:
                        value = positions[joint.name]
                        if not math.isfinite(value) or not joint.lower_limit <= value <= joint.upper_limit:
                            raise SafetyViolationError(f'{joint.name}: 現在角が可動域外です')
                    self._last_applied = self.bus.write_positions(positions)
                    self.bus.configure_watchdog()
                    self.bus.set_torque(True)
                    self.bus.verify_torque(True)
                    self._torque_enabled = True
                    self._teaching_hold = True
                else:
                    self.bus.set_torque(False)
                    self.bus.verify_torque(False)
                    self._torque_enabled = False
                    self._teaching_hold = False
                    if self._teaching == 'keyboard':
                        self.bus.set_torque(True, names=['gripper_joint'])
                        self._torque_enabled = True
                response.success = True
                response.message = '姿勢保持 ON' if request.data else '教示状態へ復帰'
            except Exception as exc:
                if self._teaching != 'off' and not self.config.read_only and self._gravity is None:
                    self.bus.set_torque(False)
                    self._torque_enabled = False
                    self._teaching_hold = False
                response.success = False
                response.message = str(exc)
        return response

    def _set_gravity(self, request, response):
        with self._lock:
            try:
                if self._teaching_hold:
                    raise SafetyViolationError('姿勢保持中は自重補償を切り替えられません')
                if self._gravity is None:
                    raise SafetyViolationError('gravity_config_fileを指定して教示ノードを起動してください')
                if request.data:
                    self._enable_gravity()
                else:
                    self._disable_gravity()
                response.success = True
                response.message = '自重補償 ON' if self._gravity_enabled else '自重補償 OFF・全軸Torque OFF'
            except Exception as exc:
                response.success = False
                response.message = str(exc)
                if self._gravity_faulted:
                    self._fault_message = str(exc)
                    self.get_logger().error(self._fault_message)
        return response

    def _on_control_mode(self, message):
        with self._lock:
            self._control_mode = message.data
            self._gripper_inhibited = message.data != 'TRAJECTORY'
            if message.data in ('FAULT', 'DISABLED'):
                self._gripper_target = None
            if self.config.gripper is not None and message.data in ('FAULT', 'DISABLED') and self._last_snapshot is not None:
                # 接触中は実測と目標が離れる。ここでは通常のstep制限を通さず
                # 実測を目標へコピーして、以前の閉指令を継続させない。
                try:
                    applied = self.bus.write_positions({'gripper_joint': self._last_snapshot.joints['gripper_joint'].position})
                    self._last_applied.update(applied)
                    self._publish_applied(applied)
                except DynamixelArmError as exc:
                    self._fault_message = str(exc)
                    self.get_logger().error(self._fault_message)

    def _on_gripper(self, message):
        with self._lock:
            if self._teaching == 'off' and self._control_mode not in {'HOLD', 'TRAJECTORY', 'MANUAL_FREE'}:
                self.get_logger().warning('現在のモードではキーボードによるグリッパ操作を受け付けません')
                return
            self._gripper_target = int(message.data)

    def _apply_keyboard_gripper(self):
        # 実測位置ではなく前回送信値を基準にし、接触中も速度制限を維持する。
        joint = self._joint_by_name['gripper_joint']
        previous = self._last_applied['gripper_joint']
        target = self.config.gripper.position(self._gripper_target)
        step = min(joint.max_command_step, joint.velocity_limit / float(self.get_parameter('update_rate_hz').value))
        applied = self.bus.write_positions({'gripper_joint': min(max(target, previous-step), previous+step)})
        self._last_applied.update(applied)
        self._publish_applied(applied)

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
            if getattr(self, "_manual_free", False) or getattr(self, "_control_mode", "") in {"MANUAL_FREE", "TORQUE_SWITCHING"}:
                return
            if self.config.gripper is not None and self._gripper_inhibited:
                requested.pop('gripper_joint', None)
                if not requested:
                    return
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
                if 'gripper_joint' in requested:
                    # 通常指令とキーボードは、後から受理したグリッパ指令を優先する。
                    self._gripper_target = None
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
            if getattr(self, '_gravity_faulted', False):
                return
            try:
                refresh_environment = (self._environment_updated_at is None or
                                       monotonic() - self._environment_updated_at >= 1.0)
                snapshot = self.bus.read_snapshot(refresh_environment=refresh_environment)
                if refresh_environment:
                    self._environment_updated_at = monotonic()
                self._last_snapshot = snapshot
                self._publish_state(snapshot)
                if self.config.gripper is not None:
                    self._gripper_closed = binary(
                        self.config.gripper.normalize(snapshot.joints['gripper_joint'].position),
                        self._gripper_closed)
                    self._gripper_state_pub.publish(Bool(data=bool(self._gripper_closed)))
                if getattr(self, '_gravity_enabled', False):
                    now = monotonic()
                    currents = self._gravity.currents(snapshot, now - self._gravity_updated_at)
                    self.bus.write_gravity_currents(currents)
                    self._gravity.previous = currents
                    self._gravity_updated_at = now
                if self._teaching_hold:
                    return
                if self._teaching != 'off':
                    if self.config.gripper is not None:
                        position = snapshot.joints['gripper_joint'].position
                        if self._teaching == 'manual':
                            self._gripper_target = binary(self.config.gripper.normalize(position),
                                                          self._gripper_target or 0)
                        if self._gripper_target is not None:
                            recorded = JointStateMsg()
                            recorded.header.stamp = self.get_clock().now().to_msg()
                            recorded.name = list(self.config.joint_names) + ['gripper_target']
                            recorded.position = [snapshot.joints[n].position for n in self.config.joint_names] + [float(self._gripper_target)]
                            self._teaching_pub.publish(recorded)
                        if self._teaching == 'keyboard' and self._gripper_target is not None and self._torque_enabled:
                            joint = next(j for j in self.config.joints if j.name == 'gripper_joint')
                            previous = self._last_applied['gripper_joint']
                            target = self.config.gripper.position(self._gripper_target)
                            step = min(joint.max_command_step, joint.velocity_limit / float(self.get_parameter('update_rate_hz').value))
                            applied = self.bus.write_positions({'gripper_joint': min(max(target, previous-step), previous+step)})
                            self._last_applied.update(applied)
                            self._publish_applied(applied)
                    return
                if (self._teaching == 'off' and not self.config.read_only and self.config.gripper is not None
                        and self._gripper_target is not None
                        and self._control_mode in {'HOLD', 'TRAJECTORY', 'MANUAL_FREE'}):
                    self._apply_keyboard_gripper()
                if self.config.read_only or getattr(self, "_manual_free", False):
                    return
                timeout = float(self.get_parameter("command_timeout_sec").value)
                if monotonic() - self._last_command_time > timeout and not self._timed_out:
                    hold = {name: state.position for name, state in snapshot.joints.items()}
                    if self.config.gripper is not None and 'gripper_joint' in self._last_applied:
                        hold['gripper_joint'] = self._last_applied['gripper_joint']
                    self._last_applied = self.bus.write_positions(hold)
                    self._timed_out = True
                    self.get_logger().warning("指令が途絶したため現在位置を保持します")
            except (DynamixelArmError, ValueError, KeyError, ArithmeticError) as exc:
                self._fault_message = str(exc)
                self.get_logger().error(self._fault_message)
                if getattr(self, '_gravity_enabled', False):
                    self._gravity_faulted = True
                    try:
                        self._disable_gravity()
                    except DynamixelArmError as stop_exc:
                        self.get_logger().error(f'補償停止失敗（Watchdogで停止）: {stop_exc}')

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
        if getattr(self, '_gravity_faulted', False):
            return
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
            KeyValue(key="gravity_compensation", value=str(getattr(self, '_gravity_enabled', False))),
            KeyValue(key="gravity_faulted", value=str(getattr(self, '_gravity_faulted', False))),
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

        for timer_name in ("_timer", "_control_status_timer", "_diagnostic_timer", "_recording_timer"):
            timer = getattr(self, timer_name, None)
            if timer is not None:
                timer.cancel()
        with self._lock:
            try:
                if self.bus.connected:
                    if getattr(self, '_gravity', None) is not None:
                        self._disable_gravity()
                    elif bool(self.get_parameter("torque_off_on_shutdown").value):
                        self.bus.set_torque(False)
                        self._torque_enabled = False
                        self.get_logger().info("終了処理: Torque OFF")
            except DynamixelArmError as exc:
                self.get_logger().error(f"Torque OFFに失敗しました: {exc}")
            finally:
                try:
                    self.bus.disconnect()
                finally:
                    self._stop_position_recording()
                    self._finish_position_plots(wait=True)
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
