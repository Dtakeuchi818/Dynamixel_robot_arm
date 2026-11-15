"""手動調整ではアームのみを解放し、実測角を検証してから再通電する。"""
from types import SimpleNamespace
from unittest.mock import MagicMock
from pathlib import Path
import threading
import pytest
from dynamixel_arm_core import load_arm_config
from dynamixel_arm_driver.motor_io_node import MotorIoNode


def node():
    n = MagicMock(spec=MotorIoNode)
    n.config = load_arm_config(Path(__file__).resolve().parents[3] / 'runtime_configs/follower.yaml')
    n.bus = MagicMock()
    n._lock = threading.RLock()
    n._control_mode = 'HOLD'
    n._manual_free = False
    n._last_applied = {'gripper_joint': .3}
    n.bus.read_snapshot.return_value = SimpleNamespace(joints={
        j.name: SimpleNamespace(position=.1) for j in n.config.joints})
    n.bus.write_positions.side_effect = lambda p: dict(p)
    return n


def call(n, hold):
    response = SimpleNamespace(success=False, message='')
    return MotorIoNode._set_manual_hold(n, SimpleNamespace(data=hold), response)


def test_free_preserves_gripper_and_blocks_commands():
    n = node()
    assert call(n, False).success
    names = n.bus.set_torque.call_args.kwargs['names']
    assert names == [f'joint_{i}' for i in range(1, 7)]
    assert n._manual_free
    MotorIoNode._on_command(n, SimpleNamespace(name=['joint_1'], position=[.5]))
    n.bus.write_positions.assert_not_called()


def test_hold_seeds_current_pose_before_torque_on():
    n = node()
    assert call(n, True).success
    assert not n._manual_free
    assert n._last_applied['joint_1'] == .1
    assert n._last_applied['gripper_joint'] == .3
    calls = n.bus.mock_calls
    write = next(i for i, c in enumerate(calls) if c[0] == 'write_positions')
    enable = next(i for i, c in enumerate(calls) if c[0] == 'set_torque' and c.args[0])
    assert write < enable
    assert 'gripper_joint' not in n.bus.write_positions.call_args.args[0]


@pytest.mark.parametrize('value', [float('nan'), 100.])
def test_invalid_pose_never_enables_torque(value):
    n = node()
    n.bus.read_snapshot.return_value.joints['joint_1'].position = value
    assert not call(n, True).success
    assert n._manual_free
    assert all(not c.args[0] for c in n.bus.set_torque.call_args_list)
    n.bus.write_positions.assert_not_called()


def test_trajectory_rejects_hold_without_bus_access():
    n = node()
    n._control_mode = 'TRAJECTORY'
    assert not call(n, True).success
    n.bus.set_torque.assert_not_called()


def test_free_overrides_trajectory_and_discards_following_commands():
    n = node()
    n._control_mode = 'TRAJECTORY'
    assert call(n, False).success
    n.bus.set_torque.assert_called_once_with(False, names=[f'joint_{i}' for i in range(1, 7)])
    for _ in range(3):
        MotorIoNode._on_command(n, SimpleNamespace(name=['joint_1'], position=[.5]))
    n.bus.write_positions.assert_not_called()
