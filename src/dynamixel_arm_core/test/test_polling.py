"""低頻度値のキャッシュと診断の部分読出しを確認する。"""
from pathlib import Path
from unittest.mock import Mock

from dynamixel_arm_core import DynamixelBus, load_arm_config
from dynamixel_arm_core.transport.fake import FakeTransport


def make_bus():
    config = load_arm_config(str(Path(__file__).parents[2] /
        'dynamixel_arm_bringup/config/follower.example.yaml'))
    transport = FakeTransport([joint.motor_id for joint in config.joints])
    transport.sync_read = Mock(wraps=transport.sync_read)
    return DynamixelBus(config, transport), transport


def test_environment_cached_but_motion_and_errors_are_fresh():
    bus, transport = make_bus()
    first = bus.read_snapshot(refresh_environment=False)
    assert transport.sync_read.call_count == 6  # 初回は未取得値を埋める
    motor_id = bus.config.joints[0].motor_id
    name = bus.config.joints[0].name
    transport.write(motor_id, 144, (120).to_bytes(2, 'little'))
    transport.write(motor_id, 146, b'\x25')  # 温度
    transport.write(motor_id, 70, b'\x04')  # hardware error
    transport.write(motor_id, 132, (2048).to_bytes(4, 'little'))
    transport.sync_read.reset_mock()
    second = bus.read_snapshot(refresh_environment=False)
    assert transport.sync_read.call_count == 4
    assert second.joints[name].voltage == first.joints[name].voltage
    assert second.joints[name].temperature == first.joints[name].temperature
    assert second.joints[name].hardware_error == 4
    assert second.joints[name].position != first.joints[name].position
    refreshed = bus.read_snapshot()
    assert refreshed.joints[name].voltage == 12.0
    assert refreshed.joints[name].temperature == 37.0


def test_control_status_can_read_one_register():
    bus, transport = make_bus()
    values = bus.read_control_status(fields=('bus_watchdog_raw',))
    assert transport.sync_read.call_count == 1
    assert all(set(item) == {'bus_watchdog_raw'} for item in values.values())
    transport.sync_read.reset_mock()
    values = bus.read_control_status()
    assert transport.sync_read.call_count == 4
    assert all('goal_position_rad' in item for item in values.values())
