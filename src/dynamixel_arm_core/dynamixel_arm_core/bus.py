"""複数Dynamixelを1台のアームとして扱う高水準API。"""

import math
from collections.abc import Callable, Mapping
from time import monotonic_ns

from .configuration import ArmConfig
from .control_table import (
    BUS_WATCHDOG,
    CURRENT_LIMIT,
    GOAL_CURRENT,
    GOAL_POSITION,
    HARDWARE_ERROR_STATUS,
    MODEL_NUMBER,
    OPERATING_MODE,
    PRESENT_CURRENT_UNIT_AMPERE,
    PRESENT_CURRENT,
    PRESENT_INPUT_VOLTAGE,
    PRESENT_INPUT_VOLTAGE_UNIT_VOLT,
    PRESENT_POSITION,
    PRESENT_TEMPERATURE,
    PRESENT_VELOCITY,
    TORQUE_ENABLE,
    Register,
    pack_little_endian,
    unpack_little_endian,
)
from .exceptions import DeviceMismatchError, SafetyViolationError
from .joint_converter import JointConverter
from .transport.base import Transport
from .types import ArmSnapshot, JointState


class DynamixelBus:
    """状態の同期読出しと位置の同期書込みを提供する。"""

    def __init__(
        self, config: ArmConfig, transport: Transport, *,
        on_positions_written: Callable[[dict[int, int]], None] | None = None,
        on_register_read: Callable[[str, dict[int, int]], None] | None = None,
        on_position_event: Callable[[str, dict[int, int], int, int, int, int | None], None] | None = None,
    ) -> None:
        self.config = config
        self.transport = transport
        self.on_positions_written = on_positions_written
        self.on_register_read = on_register_read
        self.on_position_event = on_position_event
        self._position_sequence = 0
        self._command_sequence = None
        self._joint_by_id = {joint.motor_id: joint for joint in config.joints}
        self._joint_by_name = {joint.name: joint for joint in config.joints}
        self._converters = {joint.name: JointConverter(joint) for joint in config.joints}
        self._connected = False
        self._environment_cache = None

    @property
    def connected(self) -> bool:
        return self._connected

    def connect(self) -> None:
        """ポートを開き、接続IDとモデル番号を検証する。"""

        self._environment_cache = None
        self.transport.open()
        try:
            for joint in self.config.joints:
                raw = self.transport.read(joint.motor_id, MODEL_NUMBER.address, MODEL_NUMBER.length)
                model_number = unpack_little_endian(raw)
                if joint.expected_model_number is not None and model_number != joint.expected_model_number:
                    raise DeviceMismatchError(
                        f"{joint.name}: 期待モデル番号={joint.expected_model_number}, 実機={model_number}"
                    )
            self._connected = True
        except Exception:
            self.transport.close()
            raise

    def disconnect(self) -> None:
        """リーダーは常にTorque OFF、フォロワーは呼出側の停止処理後に切断する。"""

        try:
            if self.config.read_only and self._connected:
                self.set_torque(False)
        finally:
            try:
                self.transport.close()
            finally:
                self._connected = False

    def set_torque(self, enabled: bool, names=None) -> None:
        """全軸、またはnamesで指定した軸のTorqueを切り替える。"""

        if enabled and self.config.read_only:
            raise SafetyViolationError("read_onlyアームではTorque ONを禁止しています")
        selected = self.config.joints if names is None else [self._joint_by_name[n] for n in names]
        value = b"\x01" if enabled else b"\x00"
        self.transport.sync_write(
            {joint.motor_id: value for joint in selected},
            TORQUE_ENABLE.address,
            TORQUE_ENABLE.length,
        )

    def verify_torque(self, enabled: bool, names=None) -> None:
        """同期書込みには応答がないため、通電状態を個別に読み戻す。"""
        selected = self.config.joints if names is None else [self._joint_by_name[n] for n in names]
        for joint in selected:
            actual = unpack_little_endian(self.transport.read(joint.motor_id, TORQUE_ENABLE.address, 1))
            if actual != int(enabled):
                raise SafetyViolationError(f'{joint.name}: Torque Enableが要求状態と一致しません')

    def configure_gravity_compensation(self, settings) -> None:
        """Torque OFFでのみ電流制御へ切替。元モードは終了時に復元する。"""
        if self.config.read_only:
            raise SafetyViolationError('自重補償にはread_only=falseが必要です')
        self._gravity_modes = getattr(self, '_gravity_modes', {})
        self._gravity_limits = {}
        for name, cfg in settings.items():
            joint = self._joint_by_name[name]
            if not joint.model.startswith(('XM430', 'XM540', 'XH540')):
                raise SafetyViolationError(f'{name}: 未対応の電流制御モデルです')
            motor = joint.motor_id
            if unpack_little_endian(self.transport.read(motor, TORQUE_ENABLE.address, 1)):
                raise SafetyViolationError('電流制御切替にはTorque OFFが必要です')
            limit = unpack_little_endian(self.transport.read(motor, CURRENT_LIMIT.address, 2))
            current = float(cfg['max_current_a'])
            if not math.isfinite(current) or not 0 < current <= min(limit, 32767) * PRESENT_CURRENT_UNIT_AMPERE:
                raise SafetyViolationError(f'{name}: 補償電流上限が実機Current Limitを超えています')
            self._gravity_modes.setdefault(motor, self.transport.read(motor, OPERATING_MODE.address, 1))
            if self.transport.read(motor, OPERATING_MODE.address, 1) != b'\x00':
                self.transport.write(motor, OPERATING_MODE.address, b'\x00')
            if self.transport.read(motor, OPERATING_MODE.address, 1) != b'\x00':
                raise SafetyViolationError(f'{name}: 電流制御へ切替できません')
            self.transport.write(motor, GOAL_CURRENT.address, b'\x00\x00')
            if self.transport.read(motor, GOAL_CURRENT.address, 2) != b'\x00\x00':
                raise SafetyViolationError(f'{name}: 電流を初期化できません')
            self._gravity_limits[name] = current

    def restore_gravity_modes(self) -> None:
        """全軸Torque OFFの後に呼ぶ。途中で失敗した軸は次回再試行できる。"""
        for motor, mode in list(getattr(self, '_gravity_modes', {}).items()):
            if self.transport.read(motor, TORQUE_ENABLE.address, 1) != b'\x00':
                raise SafetyViolationError('モード復元にはTorque OFFが必要です')
            self.transport.write(motor, GOAL_CURRENT.address, b'\x00\x00')
            if self.transport.read(motor, OPERATING_MODE.address, 1) != mode:
                self.transport.write(motor, OPERATING_MODE.address, mode)
            if self.transport.read(motor, OPERATING_MODE.address, 1) != mode:
                raise SafetyViolationError('元の制御モードを復元できません')
            del self._gravity_modes[motor]
        self._gravity_limits = {}

    def ensure_position_control(self) -> None:
        """前回の異常終了等で電流モードが残っていたら位置制御起動を拒否する。"""
        for joint in self.config.joints:
            mode = unpack_little_endian(self.transport.read(joint.motor_id, OPERATING_MODE.address, 1))
            allowed = (3, 5) if joint.name == 'gripper_joint' and self.config.gripper else (3,)
            if mode not in allowed:
                raise SafetyViolationError(f'{joint.name}: Operating Mode={mode}です。Torque OFFで位置制御(3)へ戻してください')

    def write_gravity_currents(self, currents) -> None:
        limits = getattr(self, '_gravity_limits', {})
        if self.config.read_only or not limits or set(currents) != set(limits):
            raise SafetyViolationError('設定済みの補償対象全軸への電流指令が必要です')
        values = {}
        for name, current in currents.items():
            if not math.isfinite(current) or abs(current) > limits[name]:
                raise SafetyViolationError(f'{name}: 補償電流が上限外です')
            raw = math.trunc(current / PRESENT_CURRENT_UNIT_AMPERE)
            values[self._joint_by_name[name].motor_id] = pack_little_endian(raw, 2)
        self.transport.sync_write(values, GOAL_CURRENT.address, 2)

    def configure_gripper(self):
        """Torque OFF中に電流ベース位置制御を明示設定する。EEPROM電流上限は変更しない。"""
        if self.config.read_only or self.config.gripper is None:
            raise SafetyViolationError('書込み可能なグリッパ設定が必要です')
        current = self.config.gripper.goal_current_raw
        if current is None:
            raise SafetyViolationError('グリッパ駆動にはgoal_current_rawの明示設定が必要です')
        joint = self._joint_by_name['gripper_joint']
        if not joint.model.startswith(('XM430', 'XM540', 'XH540')):
            raise SafetyViolationError('電流ベース位置制御はXM430/XM540/XH540用です')
        motor = joint.motor_id
        limit = unpack_little_endian(self.transport.read(motor, CURRENT_LIMIT.address, CURRENT_LIMIT.length))
        if current > limit:
            raise SafetyViolationError('goal_current_rawが実機Current Limitを超えています')
        torque = unpack_little_endian(self.transport.read(motor, TORQUE_ENABLE.address, 1))
        if torque:
            raise SafetyViolationError('グリッパ設定変更にはTorque OFFが必要です')
        mode = unpack_little_endian(self.transport.read(motor, OPERATING_MODE.address, 1))
        if mode != 5:
            self.transport.write(motor, OPERATING_MODE.address, pack_little_endian(5, 1))
        mode = unpack_little_endian(self.transport.read(motor, OPERATING_MODE.address, 1))
        if mode != 5:
            raise SafetyViolationError('グリッパを電流ベース位置制御へ切替できません')
        self.transport.write(motor, GOAL_CURRENT.address, pack_little_endian(current, 2))
        actual = unpack_little_endian(self.transport.read(motor, GOAL_CURRENT.address, 2))
        if actual != current:
            raise SafetyViolationError('グリッパGoal Currentを設定できません')

    def configure_watchdog(self) -> None:
        """通信停止時に最後の指令を保持し続けないようBus Watchdogを設定する。"""

        if self.config.read_only or self.config.bus_watchdog_ms <= 0:
            return
        # XシリーズのBus Watchdog単位は20ms。切り上げて短くなり過ぎないようにする。
        raw = max(1, min(127, (self.config.bus_watchdog_ms + 19) // 20))
        self.transport.sync_write(
            {joint.motor_id: bytes([raw]) for joint in self.config.joints},
            BUS_WATCHDOG.address,
            BUS_WATCHDOG.length,
        )

    def clear_watchdog(self) -> None:
        """起動時にTorque OFFで呼び、残留したWatchdogエラーを解除する。"""
        if self.config.read_only:
            raise SafetyViolationError("read_onlyアームのWatchdogは変更できません")
        self.transport.sync_write(
            {joint.motor_id: b"\x00" for joint in self.config.joints},
            BUS_WATCHDOG.address, BUS_WATCHDOG.length,
        )
        values = self.transport.sync_read(
            list(self._joint_by_id), BUS_WATCHDOG.address, BUS_WATCHDOG.length
        )
        if any(unpack_little_endian(value) != 0 for value in values.values()):
            raise SafetyViolationError("Bus Watchdogエラーを解除できませんでした")

    def _read_register(
        self, motor_ids: list[int], register: Register, name: str, *, signed: bool = False,
    ) -> dict[int, bytes]:
        """実際に取得した値だけを通知し、キャッシュ再利用時は通知しない。"""
        started = monotonic_ns()
        command_sequence = self._command_sequence
        values = self.transport.sync_read(motor_ids, register.address, register.length)
        finished = monotonic_ns()
        if register == PRESENT_POSITION:
            self._notify_position_event("rx", values, started, finished, command_sequence)
        if self.on_register_read is not None:
            self.on_register_read(name, {
                motor_id: unpack_little_endian(value, signed=signed)
                for motor_id, value in values.items()
            })
        return values

    def _notify_position_event(
        self, event: str, values: dict[int, bytes], started: int, finished: int,
        command_sequence: int | None,
    ) -> None:
        self._position_sequence += 1
        if self.on_position_event is not None:
            self.on_position_event(
                event, {motor_id: unpack_little_endian(value, signed=True)
                        for motor_id, value in values.items()},
                started, finished, self._position_sequence, command_sequence,
            )

    def read_snapshot(self, *, refresh_environment: bool = True) -> ArmSnapshot:
        """運動状態と異常は毎回取得し、電圧・温度は必要時だけ更新する。"""

        motor_ids = list(self._joint_by_id)
        # Python版Dynamixel SDKのGroupSyncRead#getDataが安定して扱える
        # 1/2/4 byte単位で読む。通信回数よりもモデル間の互換性を優先する。
        currents = self._read_register(motor_ids, PRESENT_CURRENT, "present_current_raw", signed=True)
        velocities = self._read_register(motor_ids, PRESENT_VELOCITY, "present_velocity_raw", signed=True)
        positions = self._read_register(motor_ids, PRESENT_POSITION, "present_position_raw", signed=True)
        if refresh_environment or self._environment_cache is None:
            voltages = self._read_register(motor_ids, PRESENT_INPUT_VOLTAGE, "present_input_voltage_raw", signed=False)
            temperatures = self._read_register(motor_ids, PRESENT_TEMPERATURE, "present_temperature_raw", signed=False)
            # 両方の取得成功後に更新し、通信失敗時は前回値を維持する。
            self._environment_cache = (voltages, temperatures)
        voltages, temperatures = self._environment_cache
        errors = self._read_register(motor_ids, HARDWARE_ERROR_STATUS, "hardware_error_raw", signed=False)

        states: dict[str, JointState] = {}
        for motor_id in motor_ids:
            joint = self._joint_by_id[motor_id]
            converter = self._converters[joint.name]
            current_raw = unpack_little_endian(currents[motor_id], signed=True)
            velocity_raw = unpack_little_endian(velocities[motor_id], signed=True)
            position_raw = unpack_little_endian(positions[motor_id], signed=True)
            voltage_raw = unpack_little_endian(voltages[motor_id])
            temperature_raw = temperatures[motor_id][0]
            current = current_raw * PRESENT_CURRENT_UNIT_AMPERE
            states[joint.name] = JointState(
                name=joint.name,
                position=converter.position_raw_to_rad(position_raw),
                velocity=converter.velocity_raw_to_rad_s(velocity_raw),
                effort=current * joint.effort_per_ampere,
                motor_current=current,
                temperature=float(temperature_raw),
                voltage=voltage_raw * PRESENT_INPUT_VOLTAGE_UNIT_VOLT,
                hardware_error=errors[motor_id][0],
            )
        return ArmSnapshot(joints=states)

    def read_control_status(
        self, fields: tuple[str, ...] | None = None,
    ) -> dict[str, dict[str, float | int]]:
        """指令系レジスタを読み戻す。モータ設定は変更しない。"""
        registers = {
            "torque_enable_actual": TORQUE_ENABLE,
            "operating_mode": OPERATING_MODE,
            "bus_watchdog_raw": BUS_WATCHDOG,
            "goal_position_raw": GOAL_POSITION,
        }
        result = {joint.name: {} for joint in self.config.joints}
        for key in (registers if fields is None else fields):
            register = registers[key]
            values = self._read_register(
                list(self._joint_by_id), register, key, signed=key == "goal_position_raw",
            )
            for motor_id, joint in self._joint_by_id.items():
                value = unpack_little_endian(values[motor_id], signed=key == "goal_position_raw")
                result[joint.name][key] = value
                if key == "goal_position_raw":
                    result[joint.name]["goal_position_rad"] = self._converters[joint.name].position_raw_to_rad(value)
        return result

    def write_positions(self, positions: Mapping[str, float]) -> dict[str, float]:
        """位置指令を関節範囲へ制限し、全モータへ同期書込みする。"""

        if self.config.read_only:
            raise SafetyViolationError("read_onlyアームへ位置指令は送れません")
        unknown = set(positions) - set(self._joint_by_name)
        if unknown:
            raise SafetyViolationError(f"未定義の関節名です: {sorted(unknown)}")

        raw_values: dict[int, bytes] = {}
        applied: dict[str, float] = {}
        for name, position in positions.items():
            converter = self._converters[name]
            limited = converter.clamp_position(float(position))
            raw_values[self._joint_by_name[name].motor_id] = pack_little_endian(
                converter.position_rad_to_raw(limited), GOAL_POSITION.length
            )
            applied[name] = limited
        started = monotonic_ns()
        self.transport.sync_write(raw_values, GOAL_POSITION.address, GOAL_POSITION.length)
        finished = monotonic_ns()
        self._command_sequence = self._position_sequence + 1
        self._notify_position_event("tx", raw_values, started, finished, self._command_sequence)
        if self.on_positions_written is not None:
            self.on_positions_written({
                motor_id: unpack_little_endian(value, signed=True)
                for motor_id, value in raw_values.items()
            })
        return applied
