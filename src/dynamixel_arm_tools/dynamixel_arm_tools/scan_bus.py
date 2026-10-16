"""指定バス上のDynamixel IDとモデル番号を読取専用で探索する。"""

import argparse

from dynamixel_arm_core.control_table import MODEL_NUMBER, unpack_little_endian
from dynamixel_arm_core.exceptions import CommunicationError
from dynamixel_arm_core.transport import DynamixelSdkTransport


def main() -> None:
    parser = argparse.ArgumentParser(description="Torqueへ触れずDynamixelを探索します")
    parser.add_argument("--port", required=True, help="例: /dev/ttyUSB0 または COM3")
    parser.add_argument("--baudrate", type=int, default=3000000)
    parser.add_argument("--min-id", type=int, default=0)
    parser.add_argument("--max-id", type=int, default=20)
    args = parser.parse_args()
    if not 0 <= args.min_id <= args.max_id <= 252:
        parser.error("ID範囲は0～252の昇順で指定してください")

    transport = DynamixelSdkTransport(args.port, args.baudrate)
    transport.open()
    found = 0
    try:
        for motor_id in range(args.min_id, args.max_id + 1):
            try:
                raw = transport.read(motor_id, MODEL_NUMBER.address, MODEL_NUMBER.length)
            except CommunicationError:
                continue
            print(f"ID={motor_id:3d} model_number={unpack_little_endian(raw)}")
            found += 1
    finally:
        transport.close()
    print(f"検出数: {found}")
