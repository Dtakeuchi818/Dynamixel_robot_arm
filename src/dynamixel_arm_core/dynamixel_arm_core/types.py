"""Dynamixelアーム内部で扱う型。"""

from dataclasses import dataclass, field
from time import monotonic


@dataclass(frozen=True)
class JointState:
    """1関節分のSI単位状態。"""

    name: str
    position: float
    velocity: float
    effort: float
    motor_current: float
    temperature: float
    voltage: float
    hardware_error: int = 0


@dataclass(frozen=True)
class JointCommand:
    """1関節へ与える位置指令。位置の単位はrad。"""

    name: str
    position: float


@dataclass(frozen=True)
class ArmSnapshot:
    """同一制御周期で取得したアーム全体の状態。"""

    joints: dict[str, JointState]
    monotonic_time: float = field(default_factory=monotonic)
    communication_ok: bool = True

