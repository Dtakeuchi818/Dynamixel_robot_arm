"""実機へ接続せず、アーム設定ファイルを読み取り検査する。"""

import argparse
import math

from dynamixel_arm_core import load_arm_config


def main() -> None:
    parser = argparse.ArgumentParser(description="アームYAMLの構造と安全設定を検査します")
    parser.add_argument("config_file")
    args = parser.parse_args()
    config = load_arm_config(args.config_file)
    print(f"name={config.name} role={config.role} read_only={config.read_only}")
    print(f"port={config.bus.port} baudrate={config.bus.baudrate}")
    for joint in config.joints:
        print(
            f"{joint.name:16s} ID={joint.motor_id:3d} model={joint.model:8s} "
            f"range=[{math.degrees(joint.lower_limit):.2f}, "
            f"{math.degrees(joint.upper_limit):.2f}] deg "
            f"([{joint.lower_limit:.3f}, {joint.upper_limit:.3f}] rad)"
        )
