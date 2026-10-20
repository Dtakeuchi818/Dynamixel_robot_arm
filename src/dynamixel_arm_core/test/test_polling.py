"""低頻度値のキャッシュと診断の部分読出しを確認する。"""
from pathlib import Path
from unittest.mock import Mock

import pytest

from dynamixel_arm_core import DynamixelBus, load_arm_config
from dynamixel_arm_core.transport.fake import FakeTransport
from dynamixel_arm_core.control_table import GOAL_POSITION
from dynamixel_arm_core.exceptions import CommunicationError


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


def test_written_raw_values_match_payload_and_failed_writes_are_not_reported():
    bus, transport = make_bus()
    callback = Mock()
    bus.on_positions_written = callback
    joint = bus.config.joints[0]
    bus.write_positions({joint.name: joint.upper_limit + 1.0})
    callback.assert_called_once_with({joint.motor_id: int.from_bytes(
        transport.read(joint.motor_id, GOAL_POSITION.address, GOAL_POSITION.length),
        'little', signed=True,
    )})
    callback.reset_mock()
    transport.sync_write = Mock(side_effect=CommunicationError('failed'))
    with pytest.raises(CommunicationError):
        bus.write_positions({joint.name: 0.0})
    callback.assert_not_called()


def test_received_values_are_signed_fresh_and_not_reported_on_failure():
    bus, transport = make_bus()
    callback = Mock()
    bus.on_register_read = callback
    motor_id = bus.config.joints[0].motor_id
    transport.write(motor_id, 126, (-12).to_bytes(2, 'little', signed=True))
    transport.write(motor_id, 128, (-34).to_bytes(4, 'little', signed=True))
    transport.write(motor_id, 132, (-56).to_bytes(4, 'little', signed=True))
    bus.read_snapshot()
    received = {call.args[0]: call.args[1] for call in callback.call_args_list}
    assert received['present_current_raw'][motor_id] == -12
    assert received['present_velocity_raw'][motor_id] == -34
    assert received['present_position_raw'][motor_id] == -56
    assert callback.call_count == 6
    callback.reset_mock()
    bus.read_snapshot(refresh_environment=False)
    assert callback.call_count == 4
    assert not {'present_input_voltage_raw', 'present_temperature_raw'} & {
        call.args[0] for call in callback.call_args_list}
    callback.reset_mock()
    bus.read_control_status(fields=('goal_position_raw',))
    assert callback.call_args.args[0] == 'goal_position_raw'
    callback.reset_mock()
    transport.sync_read.side_effect = CommunicationError('failed')
    with pytest.raises(CommunicationError):
        bus.read_snapshot()
    callback.assert_not_called()


def test_position_events_measure_io_and_pair_with_last_successful_command():
    from unittest.mock import patch

    bus, transport = make_bus()
    events = []
    bus.on_position_event = lambda *args: events.append(args)
    joint = bus.config.joints[0]
    with patch('dynamixel_arm_core.bus.monotonic_ns', side_effect=range(100, 200)):
        bus.read_snapshot()
        bus.write_positions({joint.name: joint.upper_limit + 1})
        bus.read_snapshot(refresh_environment=False)
    before, tx, rx = events
    assert before[0] == 'rx' and before[5] is None
    assert tx[0] == 'tx' and tx[4] == tx[5] == 2
    assert rx[0] == 'rx' and rx[4] == 3 and rx[5] == 2
    assert tx[2:4] == (112, 113)
    assert rx[2:4] == (118, 119)
    assert tx[1][joint.motor_id] == int.from_bytes(
        transport.read(joint.motor_id, GOAL_POSITION.address, GOAL_POSITION.length),
        'little', signed=True)
    transport.sync_write = Mock(side_effect=CommunicationError('failed'))
    with pytest.raises(CommunicationError):
        bus.write_positions({joint.name: 0})
    bus.read_snapshot(refresh_environment=False)
    assert len(events) == 4 and events[-1][5] == 2
    transport.sync_read.side_effect = CommunicationError('failed')
    with pytest.raises(CommunicationError):
        bus.read_snapshot()
    assert len(events) == 4
