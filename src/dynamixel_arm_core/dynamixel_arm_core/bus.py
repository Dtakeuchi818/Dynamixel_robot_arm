"""複数Dynamixelを1台のアームとして扱う高水準API。"""

from collections.abc import Mapping

from .configuration import ArmConfig
from .control_table import (
    BUS_WATCHDOG,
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
    pack_little_endian,
    unpack_little_endian,
)
from .exceptions import DeviceMismatchError, SafetyViolationError
from .joint_converter import JointConverter
from .transport.base import Transport
from .types import ArmSnapshot, JointState


class DynamixelBus:
    """状態の同期読出しと位置の同期書込みを提供する。"""

    def __init__(self, config: ArmConfig, transport: Transport) -> None:
        self.config = config
        self.transport = transport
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

    def set_torque(self, enabled: bool) -> None:
        """全モータのTorqueを同期して切り替える。"""

        if enabled and self.config.read_only:
            raise SafetyViolationError("read_onlyアームではTorque ONを禁止しています")
        value = b"\x01" if enabled else b"\x00"
        self.transport.sync_write(
            {joint.motor_id: value for joint in self.config.joints},
            TORQUE_ENABLE.address,
            TORQUE_ENABLE.length,
        )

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

    def read_snapshot(self, *, refresh_environment: bool = True) -> ArmSnapshot:
        """運動状態と異常は毎回取得し、電圧・温度は必要時だけ更新する。"""

        motor_ids = list(self._joint_by_id)
        # Python版Dynamixel SDKのGroupSyncRead#getDataが安定して扱える
        # 1/2/4 byte単位で読む。通信回数よりもモデル間の互換性を優先する。
        currents = self.transport.sync_read(
            motor_ids, PRESENT_CURRENT.address, PRESENT_CURRENT.length
        )
        velocities = self.transport.sync_read(
            motor_ids, PRESENT_VELOCITY.address, PRESENT_VELOCITY.length
        )
        positions = self.transport.sync_read(
            motor_ids, PRESENT_POSITION.address, PRESENT_POSITION.length
        )
        if refresh_environment or self._environment_cache is None:
            voltages = self.transport.sync_read(
                motor_ids, PRESENT_INPUT_VOLTAGE.address, PRESENT_INPUT_VOLTAGE.length
            )
            temperatures = self.transport.sync_read(
                motor_ids, PRESENT_TEMPERATURE.address, PRESENT_TEMPERATURE.length
            )
            # 両方の取得成功後に更新し、通信失敗時は前回値を維持する。
            self._environment_cache = (voltages, temperatures)
        voltages, temperatures = self._environment_cache
        errors = self.transport.sync_read(
            motor_ids, HARDWARE_ERROR_STATUS.address, HARDWARE_ERROR_STATUS.length
        )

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
            values = self.transport.sync_read(list(self._joint_by_id), register.address, register.length)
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
        self.transport.sync_write(raw_values, GOAL_POSITION.address, GOAL_POSITION.length)
        return applied
