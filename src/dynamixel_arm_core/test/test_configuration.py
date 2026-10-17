"""アーム設定の単位変換と入力検証を確認する。"""

import math
import unittest

from dynamixel_arm_core.configuration import _parse_joint
from dynamixel_arm_core.exceptions import ConfigurationError


class ConfigurationTest(unittest.TestCase):
    def setUp(self):
        self.joint = {
            "name": "joint_1",
            "id": 1,
            "model": "XM540",
            "direction": 1,
            "velocity_limit": 0.7,
        }

    def test_degree_limits_are_converted_to_radians(self):
        joint = _parse_joint({
            **self.joint,
            "lower_limit_deg": -90.0,
            "upper_limit_deg": 45.0,
        }, 0)

        self.assertAlmostEqual(joint.lower_limit, -math.pi / 2.0)
        self.assertAlmostEqual(joint.upper_limit, math.pi / 4.0)

    def test_legacy_radian_limits_remain_supported(self):
        joint = _parse_joint({
            **self.joint,
            "lower_limit": -1.25,
            "upper_limit": 0.75,
        }, 0)

        self.assertEqual(joint.lower_limit, -1.25)
        self.assertEqual(joint.upper_limit, 0.75)

    def test_degree_and_radian_limits_cannot_be_mixed(self):
        with self.assertRaisesRegex(ConfigurationError, "混在"):
            _parse_joint({
                **self.joint,
                "lower_limit_deg": -90.0,
                "upper_limit_deg": 90.0,
                "lower_limit": -1.0,
                "upper_limit": 1.0,
            }, 0)

    def test_degree_limits_require_both_bounds(self):
        with self.assertRaisesRegex(ConfigurationError, "upper_limit_deg"):
            _parse_joint({
                **self.joint,
                "lower_limit_deg": -90.0,
            }, 0)


if __name__ == "__main__":
    unittest.main()
