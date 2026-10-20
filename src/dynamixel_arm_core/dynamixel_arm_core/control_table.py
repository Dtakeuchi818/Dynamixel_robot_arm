"""XM430/XM540で共通利用するDynamixel XシリーズのControl Table定義。"""

from dataclasses import dataclass


@dataclass(frozen=True)
class Register:
    """Control Table上のレジスタ位置とバイト長。"""

    address: int
    length: int


MODEL_NUMBER = Register(0, 2)
OPERATING_MODE = Register(11, 1)
TORQUE_ENABLE = Register(64, 1)
HARDWARE_ERROR_STATUS = Register(70, 1)
BUS_WATCHDOG = Register(98, 1)
CURRENT_LIMIT = Register(38, 2)
GOAL_CURRENT = Register(102, 2)
GOAL_POSITION = Register(116, 4)
PRESENT_CURRENT = Register(126, 2)
PRESENT_VELOCITY = Register(128, 4)
PRESENT_POSITION = Register(132, 4)
PRESENT_INPUT_VOLTAGE = Register(144, 2)
PRESENT_TEMPERATURE = Register(146, 1)

PRESENT_CURRENT_UNIT_AMPERE = 0.00269
PRESENT_VELOCITY_UNIT_RPM = 0.229
PRESENT_INPUT_VOLTAGE_UNIT_VOLT = 0.1
ENCODER_TICKS_PER_REVOLUTION = 4096


def unpack_little_endian(data: bytes, signed: bool = False) -> int:
    """Control Tableから取得したリトルエンディアン列を整数へ変換する。"""

    return int.from_bytes(data, byteorder="little", signed=signed)


def pack_little_endian(value: int, length: int) -> bytes:
    """整数をDynamixel送信用のリトルエンディアン列へ変換する。"""

    mask = (1 << (length * 8)) - 1
    return (value & mask).to_bytes(length, byteorder="little", signed=False)
