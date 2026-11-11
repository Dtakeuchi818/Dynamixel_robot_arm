"""教示中の指令がグリッパだけに届き、実測と意図が同時に収録される。"""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock
from dataclasses import replace
from dynamixel_arm_core import load_arm_config
from dynamixel_arm_driver.motor_io_node import MotorIoNode

CONFIG = Path(__file__).resolve().parents[3]/'runtime_configs/teaching_gripper.yaml'


def node(mode='keyboard'):
    n = MagicMock(spec=MotorIoNode)
    n.config = load_arm_config(CONFIG)
    n._teaching = mode
    if mode == 'manual':
        n.config = replace(n.config, read_only=True)
    n._gravity = None
    n._teaching_hold = False
    n._torque_enabled = True
    n._gripper_closed = 0
    n._gripper_state_pub = MagicMock()
    n._gripper_target = 1
    n._environment_updated_at = None
    n._last_applied = {'gripper_joint': .2}
    n._lock = MagicMock()
    n.bus = MagicMock()
    n.bus.read_snapshot.return_value = SimpleNamespace(joints={
        name: SimpleNamespace(position=.2 if name == 'gripper_joint' else 0.)
        for name in n.config.joint_names})
    n.bus.write_positions.side_effect = lambda positions: positions
    n._teaching_pub = MagicMock()
    n.get_parameter.return_value = SimpleNamespace(value=50.)
    return n


def test_keyboard_ramps_only_gripper_and_records_contact_separately():
    n = node()
    MotorIoNode._update(n)
    commanded = n.bus.write_positions.call_args.args[0]
    assert set(commanded) == {'gripper_joint'}
    assert abs(commanded['gripper_joint']-.22) < 1e-10
    message = n._teaching_pub.publish.call_args.args[0]
    values = dict(zip(message.name, message.position))
    assert values['gripper_target'] == 1
    assert values['gripper_joint'] == .2


def test_manual_has_no_motor_writes_and_uses_hysteresis():
    n = node('manual')
    MotorIoNode._update(n)
    n.bus.write_positions.assert_not_called()
    # .2 radは校正範囲で0.545。前回の閉目標を保持する。
    assert n._gripper_target == 1


def test_keyboard_waits_for_first_explicit_open_or_close():
    n = node()
    n._gripper_target = None
    MotorIoNode._update(n)
    n.bus.write_positions.assert_not_called()
    n._teaching_pub.publish.assert_not_called()


def test_startup_enables_only_gripper_after_current_pose():
    n = node()
    MotorIoNode._connect_safely(n)
    assert n.bus.set_torque.call_args_list[0].args == (False,)
    assert n.bus.set_torque.call_args_list[-1].kwargs == {'names': ['gripper_joint']}
    assert n.bus.set_torque.call_args_list[-1].args == (True,)
    calls = [call[0] for call in n.bus.mock_calls]
    assert calls.index('write_positions') < calls.index('configure_watchdog')


def test_fault_cancels_contact_goal_without_slew_and_inhibits_stale_commands():
    from sensor_msgs.msg import JointState
    n = node()
    n._last_snapshot = n.bus.read_snapshot.return_value
    n._last_applied['gripper_joint'] = .7  # 接触中の閉目標
    MotorIoNode._on_control_mode(n, SimpleNamespace(data='FAULT'))
    assert n._gripper_inhibited
    assert n._last_applied['gripper_joint'] == .2
    n.bus.write_positions.reset_mock()
    MotorIoNode._on_command(n, JointState(name=['gripper_joint'], position=[.7]))
    n.bus.write_positions.assert_not_called()


def test_hold_writes_current_pose_before_enabling_torque():
    n = node()
    n._gravity_enabled = False
    response = SimpleNamespace(success=False, message='')
    MotorIoNode._set_teaching_hold(n, SimpleNamespace(data=True), response)
    assert response.success
    calls = n.bus.mock_calls
    write = next(i for i, c in enumerate(calls) if c[0] == 'write_positions')
    enable = next(i for i, c in enumerate(calls) if c[0] == 'set_torque' and c.args == (True,))
    assert write < enable
    assert n._teaching_hold
    n.bus.reset_mock()
    MotorIoNode._set_teaching_hold(n, SimpleNamespace(data=False), response)
    assert response.success
    assert not n._teaching_hold
    assert n.bus.set_torque.call_args_list[0].args == (False,)
    assert n.bus.set_torque.call_args_list[-1].kwargs == {'names': ['gripper_joint']}


def test_hold_rejects_read_only():
    n = node('manual')
    response = SimpleNamespace(success=False, message='')
    MotorIoNode._set_teaching_hold(n, SimpleNamespace(data=True), response)
    assert not response.success
    n.bus.write_positions.assert_not_called()
