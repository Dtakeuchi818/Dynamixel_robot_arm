"""YAML設定を型付き設定へ変換し、安全上重要な項目を検証する。"""

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

from .exceptions import ConfigurationError
from .gripper import GripperConfig


@dataclass(frozen=True)
class BusConfig:
    """Dynamixelシリアルバス設定。"""

    port: str
    baudrate: int
    protocol_version: float = 2.0
    read_timeout_ms: int = 20


@dataclass(frozen=True)
class JointConfig:
    """実関節とDynamixelの対応、および変換・安全制限。"""

    name: str
    motor_id: int
    model: str
    expected_model_number: int | None
    direction: int
    zero_position_raw: int
    gear_ratio: float
    lower_limit: float
    upper_limit: float
    velocity_limit: float
    max_command_step: float
    effort_per_ampere: float = 1.0


@dataclass(frozen=True)
class ArmConfig:
    """1台のアームを起動するための全設定。"""

    name: str
    role: str
    read_only: bool
    torque_on_activate: bool
    bus_watchdog_ms: int
    bus: BusConfig
    joints: tuple[JointConfig, ...]

    gripper: GripperConfig | None = None

    @property
    def joint_names(self) -> tuple[str, ...]:
        """設定順を維持した関節名を返す。"""

        return tuple(joint.name for joint in self.joints)


def _required(mapping: dict[str, Any], key: str, context: str) -> Any:
    if key not in mapping:
        raise ConfigurationError(f"{context} に必須項目 '{key}' がありません")
    return mapping[key]


def _parse_position_limits(data: dict[str, Any], context: str) -> tuple[float, float]:
    """YAMLの関節位置制限を読み、内部単位のradで返す。"""

    degree_keys = ("lower_limit_deg", "upper_limit_deg")
    radian_keys = ("lower_limit", "upper_limit")
    has_degrees = any(key in data for key in degree_keys)
    has_radians = any(key in data for key in radian_keys)

    if has_degrees and has_radians:
        raise ConfigurationError(
            f"{context} の位置制限はdeg形式とrad形式を混在させないでください"
        )
    if has_degrees:
        lower = math.radians(float(_required(data, "lower_limit_deg", context)))
        upper = math.radians(float(_required(data, "upper_limit_deg", context)))
    else:
        # 既存設定との互換性のため、接尾辞のないキーはradとして扱う。
        lower = float(_required(data, "lower_limit", context))
        upper = float(_required(data, "upper_limit", context))
    return lower, upper


def _parse_joint(data: dict[str, Any], index: int) -> JointConfig:
    context = f"joints[{index}]"
    direction = int(_required(data, "direction", context))
    if direction not in (-1, 1):
        raise ConfigurationError(f"{context}.direction は -1 または 1 にしてください")
    lower, upper = _parse_position_limits(data, context)
    if not math.isfinite(lower) or not math.isfinite(upper) or lower >= upper:
        raise ConfigurationError(f"{context} の関節範囲が逆転しています")
    gear_ratio = float(data.get("gear_ratio", 1.0))
    if not math.isfinite(gear_ratio) or gear_ratio <= 0.0:
        raise ConfigurationError(f"{context}.gear_ratio は正値にしてください")
    for key,default in (("velocity_limit", None), ("max_command_step", .05),
                        ("effort_per_ampere", 1.)):
        value = float(_required(data,key,context) if default is None else data.get(key,default))
        if not math.isfinite(value) or value <= 0:
            raise ConfigurationError(f"{context}.{key} は正の有限値にしてください")
    return JointConfig(
        name=str(_required(data, "name", context)),
        motor_id=int(_required(data, "id", context)),
        model=str(_required(data, "model", context)),
        expected_model_number=(int(data["expected_model_number"])
                               if data.get("expected_model_number") is not None else None),
        direction=direction,
        zero_position_raw=int(data.get("zero_position_raw", 2048)),
        gear_ratio=gear_ratio,
        lower_limit=lower,
        upper_limit=upper,
        velocity_limit=float(_required(data, "velocity_limit", context)),
        max_command_step=float(data.get("max_command_step", 0.05)),
        effort_per_ampere=float(data.get("effort_per_ampere", 1.0)),
    )


def load_arm_config(path: str | Path) -> ArmConfig:
    """YAMLを読み込み、危険な矛盾や重複IDを検証する。"""

    with Path(path).open("r", encoding="utf-8") as stream:
        raw = yaml.safe_load(stream) or {}
    arm = _required(raw, "arm", "root")
    bus_raw = _required(raw, "bus", "root")
    joint_list = _required(raw, "joints", "root")
    if not isinstance(joint_list, list) or not joint_list:
        raise ConfigurationError("joints は1件以上のリストにしてください")
    joints = tuple(_parse_joint(item, index) for index, item in enumerate(joint_list))
    if len({j.name for j in joints}) != len(joints):
        raise ConfigurationError("関節名が重複しています")
    if len({j.motor_id for j in joints}) != len(joints):
        raise ConfigurationError("同一バス内でDynamixel IDが重複しています")
    role = str(arm.get("role", "follower"))
    if role not in {"leader", "follower", "mock"}:
        raise ConfigurationError("arm.role は leader、follower、mock のいずれかです")
    read_only = bool(arm.get("read_only", role == "leader"))
    torque_on_activate = bool(arm.get("torque_on_activate", False))
    if read_only and torque_on_activate:
        raise ConfigurationError("read_onlyアームではTorque ONできません")
    gripper = None
    if 'gripper' in raw:
        g = raw['gripper']
        gripper = GripperConfig(float(g['open_rad']), float(g['closed_rad']), g.get('goal_current_raw'))
        joint = next((j for j in joints if j.name == 'gripper_joint'), None)
        if joint is None or gripper.open_rad == gripper.closed_rad or any(
                not math.isfinite(q) or not joint.lower_limit <= q <= joint.upper_limit
                for q in (gripper.open_rad, gripper.closed_rad)):
            raise ConfigurationError('gripperの開閉位置は可動域内の異なる有限値が必要です')
    return ArmConfig(
        gripper=gripper,
        name=str(_required(arm, "name", "arm")), role=role,
        read_only=read_only, torque_on_activate=torque_on_activate,
        bus_watchdog_ms=int(arm.get("bus_watchdog_ms", 200)),
        bus=BusConfig(port=str(_required(bus_raw, "port", "bus")),
                      baudrate=int(_required(bus_raw, "baudrate", "bus")),
                      protocol_version=float(bus_raw.get("protocol_version", 2.0)),
                      read_timeout_ms=int(bus_raw.get("read_timeout_ms", 20))),
        joints=joints,
    )
