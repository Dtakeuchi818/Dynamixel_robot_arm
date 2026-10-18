"""URDF・ROSノードを使わず、選択した1モータだけを検査する。"""

import argparse
import math
import sys
import time

from dynamixel_arm_core.configuration import load_arm_config
from dynamixel_arm_core.control_table import (
    BUS_WATCHDOG, GOAL_POSITION, HARDWARE_ERROR_STATUS, MODEL_NUMBER,
    OPERATING_MODE, PRESENT_POSITION, TORQUE_ENABLE, Register,
    pack_little_endian, unpack_little_endian,
)
from dynamixel_arm_core.joint_converter import JointConverter
from dynamixel_arm_core.transport import DynamixelSdkTransport


DRIVE_MODE = Register(10, 1)
HOMING_OFFSET = Register(20, 4)
MIN_POSITION = Register(52, 4)
MAX_POSITION = Register(48, 4)
PROFILE_ACCELERATION = Register(108, 4)
PROFILE_VELOCITY = Register(112, 4)


def check_motor(config, joint_name, transport, delta=None, execute=False):
    """delta未指定では一切書き込まない。動作後は選択軸のTorqueをOFFにする。"""
    joint = next((j for j in config.joints if j.name == joint_name), None)
    if joint is None:
        raise ValueError(f"未定義の関節: {joint_name}")
    if not 0 <= joint.motor_id <= 252 or config.bus.protocol_version != 2.0:
        raise ValueError("IDは0～252、Protocolは2.0を指定してください")
    if execute and delta is None:
        raise ValueError("--executeには--deltaが必要です")
    if delta is not None and (not math.isfinite(delta) or not 0 < abs(delta) <= 0.05):
        raise ValueError("deltaは0以外の有限値で、絶対値0.05 rad以下にしてください")
    converter = JointConverter(joint)

    def read(reg, signed=False):
        return unpack_little_endian(
            transport.read(joint.motor_id, reg.address, reg.length), signed=signed
        )

    def write(reg, value):
        transport.write(joint.motor_id, reg.address, pack_little_endian(value, reg.length))

    cleanup = False
    saved = {}
    transport.open()
    try:
        model = read(MODEL_NUMBER)
        print(f"{joint.name}: ID={joint.motor_id} model_number={model}")
        if joint.expected_model_number is not None and model != joint.expected_model_number:
            raise ValueError("expected_model_numberと実機が一致しません")
        # 対応するXM430/XM540のControl Tableだけを扱う。
        if model not in (1020, 1030, 1120, 1130):
            raise ValueError("このコマンドはXM430-W350/W210、XM540-W150/W270専用です")
        raw = read(PRESENT_POSITION, signed=True)
        torque = read(TORQUE_ENABLE)
        mode = read(OPERATING_MODE)
        drive = read(DRIVE_MODE)
        error = read(HARDWARE_ERROR_STATUS)
        watchdog = read(BUS_WATCHDOG)
        current = converter.position_raw_to_rad(raw)
        print(f"position_raw={raw} position_rad={current:.6f} torque={torque} "
              f"operating_mode={mode} drive_mode={drive} hardware_error={error} "
              f"bus_watchdog={watchdog}")
        if delta is None:
            return
        if config.read_only or joint.expected_model_number is None:
            raise ValueError("動作確認はread_only: falseとexpected_model_numberの指定が必要です")
        values = (joint.lower_limit, joint.upper_limit, joint.velocity_limit,
                  joint.gear_ratio, joint.max_command_step)
        if not all(math.isfinite(v) for v in values) or min(values[2:]) <= 0:
            raise ValueError("可動域・速度・減速比・stepには有限で適切な値が必要です")
        if torque != 0 or mode != 3 or drive != 0 or read(HOMING_OFFSET, signed=True) != 0:
            raise ValueError("Torque OFF、Operating Mode=3、Drive Mode=0、Homing Offset=0が必要です")
        if error or watchdog:
            raise ValueError("Hardware ErrorまたはBus Watchdogが有効です。原因・既存運転を確認してください")
        target = current + delta
        target_raw = converter.position_rad_to_raw(target)
        # 小さいdeltaが丸めで消えたり、制限外の角度へクランプされたりしないよう拒否する。
        actual_target = converter.position_raw_to_rad(target_raw)
        if abs(actual_target - current) > 0.05:
            raise ValueError("エンコーダ丸め後の変位が0.05 radを超えます。deltaを小さくしてください")
        low, high = read(MIN_POSITION), read(MAX_POSITION)
        if not (0 <= low <= raw <= high <= 4095 and low <= target_raw <= high):
            raise ValueError("現在位置または目標が単回転・モータ内部の位置制限外です")
        if not all(joint.lower_limit <= q <= joint.upper_limit
                   for q in (current, target, actual_target)):
            raise ValueError("現在位置または目標がYAMLの可動域外です。原点と制限を確認してください")
        if abs(target_raw - raw) <= 2:
            raise ValueError("deltaが到達判定の許容差2 count以下です")
        # Profile Velocity単位は0.229 rpm。設定速度以下かつ約0.05 rad/s以下。
        unit_speed = 0.229 * 2 * math.pi / 60 / joint.gear_ratio
        profile = math.floor(min(0.05, joint.velocity_limit) / unit_speed)
        if profile < 1:
            raise ValueError("指定速度がProfile Velocityの最小単位未満です")
        print(f"目標: raw={raw} -> {target_raw}, rad={actual_target:.6f}, "
              f"最大速度={profile * unit_speed:.6f} rad/s")
        if not execute:
            print("計画のみ。書込みなし。実行する場合は--executeを追加してください")
            return
        saved = {reg: read(reg) for reg in (PROFILE_VELOCITY, PROFILE_ACCELERATION)}
        # 最初の書込みが通信エラーでも、Torque OFFを試みる。
        cleanup = True
        write(PROFILE_VELOCITY, profile)
        write(PROFILE_ACCELERATION, 1)
        write(BUS_WATCHDOG, 25)  # 500 ms。通信不能時も無制限に動作させない。
        write(GOAL_POSITION, raw)
        write(TORQUE_ENABLE, 1)
        if read(TORQUE_ENABLE) != 1 or abs(read(PRESENT_POSITION, signed=True) - raw) > 2:
            raise RuntimeError("Torque ON後に状態が変化しました。支持・位置基準を確認してください")
        write(GOAL_POSITION, target_raw)
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            actual = read(PRESENT_POSITION, signed=True)
            if read(HARDWARE_ERROR_STATUS) or read(TORQUE_ENABLE) != 1:
                raise RuntimeError("モータ異常またはTorque OFFを検出しました")
            if not min(raw, target_raw) - 4 <= actual <= max(raw, target_raw) + 4:
                raise RuntimeError("予定した範囲を超える位置変化を検出しました")
            if abs(actual - target_raw) <= 2:
                print(f"到達: position_raw={actual}（許容差2 count）。Torque OFFにします")
                return
            time.sleep(0.05)
        raise RuntimeError("10秒以内に到達しませんでした。負荷・配線・電流制限等を確認してください")
    finally:
        try:
            if cleanup:
                # OFFが確認できない場合は設定復元よりも電源遮断の案内を優先する。
                try:
                    write(TORQUE_ENABLE, 0)
                    if read(TORQUE_ENABLE) != 0:
                        raise RuntimeError("Torque OFFの読戻しに失敗しました")
                except Exception:
                    print("Torque OFFを確認できません。物理的にモータ電源を遮断してください", file=sys.stderr)
                    raise
                write(BUS_WATCHDOG, 0)
                for reg, value in saved.items():
                    write(reg, value)
        finally:
            transport.close()


def main():
    parser = argparse.ArgumentParser(description="選択した1軸の状態読出し／微小動作確認（URDF不要）")
    parser.add_argument("--config", required=True, help="アーム設定YAML")
    parser.add_argument("--joint", required=True, help="例: joint_1")
    parser.add_argument("--delta", type=float, help="現在角からの変位rad、絶対値0.05以下")
    parser.add_argument("--execute", action="store_true", help="計画を実行し、終了時にTorque OFF")
    args = parser.parse_args()
    try:
        config = load_arm_config(args.config)
        transport = DynamixelSdkTransport(config.bus.port, config.bus.baudrate, config.bus.protocol_version)
        check_motor(config, args.joint, transport, args.delta, args.execute)
    except KeyboardInterrupt:
        raise SystemExit(130)
    except Exception as exc:
        print(f"実機チェック失敗: {exc}", file=sys.stderr)
        raise SystemExit(1)


if __name__ == "__main__":
    main()
