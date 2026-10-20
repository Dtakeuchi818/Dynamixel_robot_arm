"""グリッパ校正と二値化。0=開、1=閉。"""
from dataclasses import dataclass
import math

@dataclass(frozen=True)
class GripperConfig:
    open_rad: float
    closed_rad: float

    goal_current_raw: int | None = None

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (self.open_rad, self.closed_rad)) or self.open_rad == self.closed_rad:
            raise ValueError('グリッパ開閉位置は異なる有限値が必要です')
        if self.goal_current_raw is not None and (type(self.goal_current_raw) is not int or not 1 <= self.goal_current_raw <= 2047):
            raise ValueError('goal_current_rawは1..2047の整数が必要です')

    def normalize(self, position):
        if not math.isfinite(position):
            raise ValueError('グリッパ位置は有限値が必要です')
        return min(1., max(0., (position-self.open_rad)/(self.closed_rad-self.open_rad)))

    def position(self, closed):
        return self.closed_rad if closed else self.open_rad


def binary(value, previous=0):
    if not math.isfinite(value):
        raise ValueError('グリッパ目標は有限値が必要です')
    return 1 if value >= .6 else 0 if value <= .4 else int(previous)
