"""実機への書込み範囲と失敗時のTorque OFFを検証する。"""

from dataclasses import replace
from pathlib import Path
import unittest
from unittest.mock import patch

from dynamixel_arm_core.configuration import load_arm_config
from dynamixel_arm_core.control_table import (
    GOAL_POSITION, PRESENT_POSITION, TORQUE_ENABLE,
    pack_little_endian,
)
from dynamixel_arm_core.transport import FakeTransport
from dynamixel_arm_tools.check_motor import check_motor


class MotorTransport(FakeTransport):
    def __init__(self, fail_on_goal=False, fail_on_enable=False, fail_on_position=False):
        super().__init__([1, 2])
        self.writes = []
        self.fail_on_goal = fail_on_goal
        self.fail_on_enable = fail_on_enable
        self.fail_on_position = fail_on_position
        for address, length, value in ((0, 2, 1020), (11, 1, 3), (48, 4, 4095),
                                       (132, 4, 2048), (112, 4, 30), (108, 4, 10)):
            super().write(1, address, pack_little_endian(value, length))

    def write(self, motor_id, address, data):
        self.writes.append((motor_id, address, data))
        super().write(motor_id, address, data)
        if address == TORQUE_ENABLE.address and data == b"\x01" and self.fail_on_enable:
            raise RuntimeError("Torque ON後の応答喪失")
        if address == GOAL_POSITION.address:
            if self.fail_on_goal:
                raise RuntimeError("通信失敗")
            super().write(motor_id, PRESENT_POSITION.address, data)

    def read(self, motor_id, address, length):
        if (self.fail_on_position and address == PRESENT_POSITION.address
                and super().read(1, TORQUE_ENABLE.address, 1) == b"\x01"):
            raise RuntimeError("Torque ON後の読出し失敗")
        return super().read(motor_id, address, length)


class CheckMotorTest(unittest.TestCase):
    def setUp(self):
        root = Path(__file__).resolve().parents[2]
        config = load_arm_config(root / "dynamixel_arm_bringup/config/motor_check.example.yaml")
        self.config = replace(config, joints=(replace(config.joints[0], expected_model_number=1020),))

    def test_read_and_plan_never_write(self):
        for delta in (None, 0.02):
            transport = MotorTransport()
            check_motor(self.config, "joint_1", transport, delta)
            self.assertEqual(transport.writes, [])
            self.assertFalse(transport._opened)

    def test_move_only_selected_id_and_restore(self):
        transport = MotorTransport()
        check_motor(self.config, "joint_1", transport, 0.02, True)
        self.assertEqual({item[0] for item in transport.writes}, {1})
        self.assertEqual(transport.read(1, 64, 1), b"\x00")
        self.assertEqual(transport.read(1, 98, 1), b"\x00")
        self.assertEqual(int.from_bytes(transport.read(1, 112, 4), "little"), 30)
        self.assertEqual(int.from_bytes(transport.read(1, 108, 4), "little"), 10)

    def test_unsafe_conditions_never_write(self):
        # Torque ON、自動Torque ON、時間プロファイル、別モード、異常、位置基準のずれ。
        for address, length, value in ((64, 1, 1), (10, 1, 8), (10, 1, 4),
                                       (11, 1, 4), (70, 1, 1), (98, 1, 255),
                                       (20, 4, 1), (132, 4, 7000), (0, 2, 999)):
            transport = MotorTransport()
            FakeTransport.write(transport, 1, address, pack_little_endian(value, length))
            with self.assertRaises(ValueError):
                check_motor(self.config, "joint_1", transport, 0.02, True)
            self.assertEqual(transport.writes, [])

    def test_invalid_delta_never_writes(self):
        for delta in (float("nan"), float("inf"), 0, 0.051, -0.051, 0.000001):
            transport = MotorTransport()
            with self.assertRaises(ValueError):
                check_motor(self.config, "joint_1", transport, delta, True)
            self.assertEqual(transport.writes, [])

    def test_target_outside_yaml_limits_is_rejected(self):
        transport = MotorTransport()
        config = replace(self.config, joints=(replace(self.config.joints[0], upper_limit=0.01),))
        with self.assertRaises(ValueError):
            check_motor(config, "joint_1", transport, 0.02, True)
        self.assertEqual(transport.writes, [])

    def test_missing_model_and_readonly_are_rejected(self):
        for config in (replace(self.config, read_only=True),
                       replace(self.config, joints=(replace(self.config.joints[0], expected_model_number=None),))):
            transport = MotorTransport()
            with self.assertRaises(ValueError):
                check_motor(config, "joint_1", transport, 0.02, True)
            self.assertEqual(transport.writes, [])

    def test_errors_attempt_torque_off_and_close(self):
        for kwargs in ({"fail_on_goal": True}, {"fail_on_enable": True}, {"fail_on_position": True}):
            transport = MotorTransport(**kwargs)
            with self.assertRaises(RuntimeError):
                check_motor(self.config, "joint_1", transport, 0.02, True)
            self.assertIn((1, TORQUE_ENABLE.address, b"\x00"), transport.writes)
            self.assertEqual(transport.read(1, 64, 1), b"\x00")
            self.assertFalse(transport._opened)

    def test_timeout_turns_torque_off(self):
        transport = MotorTransport()
        original_write = transport.write

        def stuck_write(motor_id, address, data):
            original_write(motor_id, address, data)
            if address == GOAL_POSITION.address:
                FakeTransport.write(transport, 1, PRESENT_POSITION.address,
                                    pack_little_endian(2048, 4))

        transport.write = stuck_write
        with patch("dynamixel_arm_tools.check_motor.time.monotonic", side_effect=[0.0, 11.0]):
            with self.assertRaisesRegex(RuntimeError, "10秒"):
                check_motor(self.config, "joint_1", transport, 0.02, True)
        self.assertEqual(transport.read(1, 64, 1), b"\x00")
        self.assertFalse(transport._opened)

    def test_unexpected_movement_turns_torque_off(self):
        transport = MotorTransport()
        original_write = transport.write

        def overshoot_write(motor_id, address, data):
            original_write(motor_id, address, data)
            if address == GOAL_POSITION.address and int.from_bytes(data, "little") != 2048:
                FakeTransport.write(transport, 1, PRESENT_POSITION.address,
                                    pack_little_endian(2100, 4))

        transport.write = overshoot_write
        with self.assertRaisesRegex(RuntimeError, "範囲"):
            check_motor(self.config, "joint_1", transport, 0.02, True)
        self.assertEqual(transport.read(1, 64, 1), b"\x00")
        self.assertFalse(transport._opened)


if __name__ == "__main__":
    unittest.main()
