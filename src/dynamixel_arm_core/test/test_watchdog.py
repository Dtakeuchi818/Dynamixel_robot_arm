"""Watchdog解除の書込みと読戻しを確認する。"""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from dynamixel_arm_core.bus import DynamixelBus
from dynamixel_arm_core.exceptions import SafetyViolationError


def make_bus(readback, read_only=False):
    bus = object.__new__(DynamixelBus)
    bus.config = SimpleNamespace(read_only=read_only, joints=[SimpleNamespace(motor_id=2)])
    bus._joint_by_id = {2: bus.config.joints[0]}
    bus.transport = Mock()
    bus.transport.sync_read.return_value = {2: bytes([readback])}
    return bus


def test_clear_writes_zero_and_verifies():
    bus = make_bus(0)
    bus.clear_watchdog()
    bus.transport.sync_write.assert_called_once_with({2: b'\x00'}, 98, 1)
    bus.transport.sync_read.assert_called_once_with([2], 98, 1)


def test_latched_error_is_rejected():
    with pytest.raises(SafetyViolationError):
        make_bus(255).clear_watchdog()


def test_read_only_never_writes():
    bus = make_bus(0, read_only=True)
    with pytest.raises(SafetyViolationError):
        bus.clear_watchdog()
    bus.transport.sync_write.assert_not_called()
