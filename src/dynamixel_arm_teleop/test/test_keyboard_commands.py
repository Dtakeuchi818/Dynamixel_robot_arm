"""Keyboard command timing tests without starting ROS nodes or hardware."""

from types import SimpleNamespace
import io
import os
from unittest.mock import Mock, patch

from rclpy.serialization import serialize_message

from dynamixel_arm_teleop.keyboard_servo import KeyboardReader, KeyboardServo


def test_buffered_stdin_does_not_delay_mode_joint_or_sign_keys():
    read_fd, write_fd = os.pipe()
    try:
        with io.TextIOWrapper(os.fdopen(read_fd, "rb")) as stream:
            with patch("dynamixel_arm_teleop.keyboard_servo.sys.stdin", stream):
                reader = KeyboardReader()
                os.write(write_fd, b"m2+-")
                assert [reader.read() for _ in range(4)] == ["m", "2", "+", "-"]
                assert reader.read() is None
                reader.close()
    finally:
        os.close(write_fd)


class Harness:
    _poll = KeyboardServo._poll
    _handle_key = KeyboardServo._handle_key
    _publish_twist = KeyboardServo._publish_twist
    _publish_joint = KeyboardServo._publish_joint
    _publish_zero = KeyboardServo._publish_zero

    def __init__(self, mode="cartesian"):
        self._mode = mode
        self._confirmed_mode = mode
        self._selected_joint = 2
        self._last_input = 0.0
        self._sent_stop = True
        self._motion_key = None
        self._reader = Mock()
        self._reader.read.return_value = None
        self._twist_pub = Mock()
        self._joint_pub = Mock()

    def get_parameter(self, name):
        return SimpleNamespace(value={
            "linear_speed": 0.04, "angular_speed": 0.25,
            "joint_speed": 0.25, "command_timeout_sec": 0.15,
            "planning_frame": "base_link",
        }[name])

    def get_clock(self):
        from builtin_interfaces.msg import Time
        return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time))

    def get_logger(self):
        return Mock()


def test_twist_is_repeated_until_timeout_then_stops():
    node = Harness()
    with patch("dynamixel_arm_teleop.keyboard_servo.monotonic", return_value=1.0):
        node._reader.read.return_value = "w"
        node._poll()
    node._reader.read.return_value = None
    with patch("dynamixel_arm_teleop.keyboard_servo.monotonic", return_value=1.02):
        node._poll()
    assert node._twist_pub.publish.call_count == 2
    for call in node._twist_pub.publish.call_args_list:
        message = call.args[0]
        assert message.twist.linear.x == 0.04
        serialize_message(message)
    with patch("dynamixel_arm_teleop.keyboard_servo.monotonic", return_value=1.16):
        node._poll()
        node._poll()
    assert node._twist_pub.publish.call_count == 3
    assert node._twist_pub.publish.call_args.args[0].twist.linear.x == 0.0
    assert node._motion_key is None


def test_joint_stop_and_selection_cancel_previous_motion():
    node = Harness("joint")
    node._reader.read.return_value = "-"
    node._poll()
    message = node._joint_pub.publish.call_args.args[0]
    assert message.joint_names == ["joint_2"]
    assert list(message.velocities) == [-0.25]
    serialize_message(message)
    node._reader.read.return_value = "3"
    node._poll()
    message = node._joint_pub.publish.call_args.args[0]
    assert message.joint_names == ["joint_2"]
    assert list(message.velocities) == [0.0]
    assert node._selected_joint == 3
    assert node._motion_key is None


def test_motion_is_blocked_until_mode_is_confirmed():
    node = Harness()
    node._confirmed_mode = None
    node._reader.read.return_value = "w"
    node._poll()
    node._twist_pub.publish.assert_not_called()


def test_each_joint_and_sign_targets_only_selected_axis():
    for joint in range(1, 7):
        for key, speed in (("+", 0.25), ("=", 0.25), ("-", -0.25)):
            node = Harness("joint")
            node._reader.read.return_value = str(joint)
            node._poll()
            node._joint_pub.reset_mock()
            node._reader.read.return_value = key
            node._poll()
            message = node._joint_pub.publish.call_args.args[0]
            assert message.joint_names == [f"joint_{joint}"]
            assert list(message.velocities) == [speed]
            node._twist_pub.publish.assert_not_called()
