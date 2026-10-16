"""ROSメッセージを外へ漏らさないための公開データ型。"""

from dataclasses import dataclass


@dataclass(frozen=True)
class ArmObservation:
    """ある時刻に観測した全関節の状態。

    辞書のキーは設定ファイルの関節名で、単位はSI単位系を用いる。
    """

    timestamp_sec: float
    position: dict[str, float]
    velocity: dict[str, float]
    effort: dict[str, float]


@dataclass(frozen=True)
class ArmRuntimeStatus:
    """制御モードと故障状態のスナップショット。"""

    mode: str
    control_owner: str
    ready: bool
    faulted: bool
    message: str
