"""診断通信の分散とエラー保持を確認する。"""
from types import SimpleNamespace
from unittest.mock import MagicMock

from dynamixel_arm_core.exceptions import CommunicationError
from dynamixel_arm_driver.motor_io_node import MotorIoNode


def make_node():
    node = SimpleNamespace(
        _lock=MagicMock(), bus=MagicMock(), _control_status={},
        _control_status_index=0, _control_status_error='')
    node.bus.read_control_status.side_effect = lambda fields: {'joint_1': {fields[0]: 1}}
    return node


def test_rotates_fields_and_merges_cache():
    node = make_node()
    for _ in range(4):
        MotorIoNode._read_control_status(node)
    assert [c.kwargs['fields'] for c in node.bus.read_control_status.call_args_list] == [
        ('bus_watchdog_raw',), ('torque_enable_actual',),
        ('operating_mode',), ('goal_position_raw',)]
    assert len(node._control_status['joint_1']) == 4
    assert node._control_status_index == 0


def test_failed_field_is_retried_and_cache_preserved():
    node = make_node()
    node._control_status = {'joint_1': {'bus_watchdog_raw': 255}}
    node.bus.read_control_status.side_effect = CommunicationError('timeout')
    MotorIoNode._read_control_status(node)
    assert 'timeout' in node._control_status_error
    assert node._control_status_index == 0
    assert node._control_status['joint_1']['bus_watchdog_raw'] == 255
    node.bus.read_control_status.side_effect = None
    node.bus.read_control_status.return_value = {'joint_1': {'bus_watchdog_raw': 0}}
    MotorIoNode._read_control_status(node)
    assert node._control_status_error == ''
    assert node._control_status_index == 1


def test_environment_refresh_is_limited_to_once_per_second():
    from unittest.mock import patch

    node = MagicMock(spec=MotorIoNode)
    node.bus = MagicMock()
    node._lock = MagicMock()
    node.config = SimpleNamespace(read_only=True)
    node._teaching = 'off'
    node._environment_updated_at = None
    with patch('dynamixel_arm_driver.motor_io_node.monotonic', return_value=10.0):
        MotorIoNode._update(node)
    with patch('dynamixel_arm_driver.motor_io_node.monotonic', return_value=10.1):
        MotorIoNode._update(node)
    with patch('dynamixel_arm_driver.motor_io_node.monotonic', return_value=11.0):
        MotorIoNode._update(node)
    assert [c.kwargs['refresh_environment'] for c in node.bus.read_snapshot.call_args_list] == [
        True, False, True]
    assert node._publish_state.call_count == 3


def test_raw_command_output_can_be_toggled(capsys):
    settings = {'log_raw_commands': False, 'use_fake_transport': False}
    node = SimpleNamespace(
        get_parameter=lambda name: SimpleNamespace(value=settings[name]),
        get_fully_qualified_name=lambda: '/follower/motor_io',
    )
    MotorIoNode._log_raw_commands(node, {1: 2048})
    assert capsys.readouterr().out == ''
    settings['log_raw_commands'] = True
    MotorIoNode._log_raw_commands(node, {1: 2048, 2: -100})
    assert 'Goal Position TX (SDK): id=1 raw=2048, id=2 raw=-100' in capsys.readouterr().out
    settings['use_fake_transport'] = True
    MotorIoNode._log_raw_commands(node, {1: 2048})
    assert '(FAKE)' in capsys.readouterr().out
    settings['log_raw_commands'] = False
    MotorIoNode._log_raw_commands(node, {1: 2048})
    assert capsys.readouterr().out == ''


def test_raw_received_output_can_be_toggled(capsys):
    settings = {'log_raw_states': False, 'use_fake_transport': False}
    node = SimpleNamespace(
        get_parameter=lambda name: SimpleNamespace(value=settings[name]),
        get_fully_qualified_name=lambda: '/follower/motor_io',
    )
    MotorIoNode._log_raw_states(node, 'present_position_raw', {1: 2048})
    assert capsys.readouterr().out == ''
    settings['log_raw_states'] = True
    MotorIoNode._log_raw_states(node, 'present_position_raw', {1: 2048, 2: -100})
    assert 'present_position_raw RX (SDK): id=1 raw=2048, id=2 raw=-100' in capsys.readouterr().out
    for register in ('present_current_raw', 'present_velocity_raw', 'present_input_voltage_raw',
                     'present_temperature_raw', 'hardware_error_raw', 'goal_position_raw',
                     'torque_enable_actual', 'operating_mode', 'bus_watchdog_raw'):
        MotorIoNode._log_raw_states(node, register, {1: 12})
    assert capsys.readouterr().out == ''
    settings['use_fake_transport'] = True
    MotorIoNode._log_raw_states(node, 'present_position_raw', {1: -12})
    assert 'present_position_raw RX (FAKE): id=1 raw=-12' in capsys.readouterr().out
    settings['log_raw_states'] = False
    MotorIoNode._log_raw_states(node, 'present_position_raw', {1: 2048})
    assert capsys.readouterr().out == ''
