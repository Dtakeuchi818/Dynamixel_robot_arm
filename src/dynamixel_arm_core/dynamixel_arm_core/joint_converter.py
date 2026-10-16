"""Dynamixelの生値とロボット関節のSI単位を相互変換する。"""

import math

from .configuration import JointConfig
from .control_table import ENCODER_TICKS_PER_REVOLUTION, PRESENT_VELOCITY_UNIT_RPM


class JointConverter:
    """ゼロ点、回転方向、外部減速比を含む単位変換器。"""

    def __init__(self, config: JointConfig) -> None:
        self.config = config

    def position_raw_to_rad(self, raw: int) -> float:
        motor_rad = (raw - self.config.zero_position_raw) * 2.0 * math.pi / ENCODER_TICKS_PER_REVOLUTION
        return self.config.direction * motor_rad / self.config.gear_ratio

    def position_rad_to_raw(self, position: float) -> int:
        motor_rad = position * self.config.gear_ratio * self.config.direction
        return round(self.config.zero_position_raw + motor_rad * ENCODER_TICKS_PER_REVOLUTION / (2.0 * math.pi))

    def velocity_raw_to_rad_s(self, raw: int) -> float:
        motor_rad_s = raw * PRESENT_VELOCITY_UNIT_RPM * 2.0 * math.pi / 60.0
        return self.config.direction * motor_rad_s / self.config.gear_ratio

    def clamp_position(self, position: float) -> float:
        return min(max(position, self.config.lower_limit), self.config.upper_limit)

