"""通常followerのキー目標はアームと独立し、後から受理した指令を優先する。"""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock
import threading
import pytest
from dynamixel_arm_core import load_arm_config
from dynamixel_arm_driver.motor_io_node import MotorIoNode


def node(mode):
    n = MagicMock(spec=MotorIoNode)
    n.config = load_arm_config(Path(__file__).resolve().parents[3] / 'runtime_configs/follower_gripper_fold_exp.yaml')
    n._joint_by_name = {j.name: j for j in n.config.joints}
    n._lock = threading.RLock()
    n._teaching = 'off'
    n._control_mode = mode
    n._gripper_target = None
    n._gripper_inhibited = mode != 'TRAJECTORY'
    n._manual_free = mode == 'MANUAL_FREE'
    n._last_applied = {'gripper_joint': n.config.gripper.open_rad}
    n.bus = MagicMock()
    n.bus.write_positions.side_effect = lambda p: dict(p)
    n.get_parameter.return_value = SimpleNamespace(value=50.)
    return n


@pytest.mark.parametrize('mode', ['HOLD', 'TRAJECTORY', 'MANUAL_FREE'])
def test_key_moves_only_gripper_with_velocity_limit(mode):
    n = node(mode)
    MotorIoNode._on_gripper(n, SimpleNamespace(data=True))
    assert n._gripper_target == 1
    start = n._last_applied['gripper_joint']
    MotorIoNode._apply_keyboard_gripper(n)
    positions = n.bus.write_positions.call_args.args[0]
    assert set(positions) == {'gripper_joint'}
    joint = n._joint_by_name['gripper_joint']
    assert abs(positions['gripper_joint'] - start) <= min(joint.max_command_step, joint.velocity_limit / 50.) + 1e-12
    assert abs(positions['gripper_joint'] - n.config.gripper.closed_rad) < abs(start - n.config.gripper.closed_rad)
    n.bus.set_torque.assert_not_called()


@pytest.mark.parametrize('mode', ['FAULT', 'DISABLED', 'TORQUE_SWITCHING'])
def test_inhibited_modes_reject_keyboard(mode):
    n = node(mode)
    MotorIoNode._on_gripper(n, SimpleNamespace(data=True))
    assert n._gripper_target is None


def test_latest_gripper_command_wins_and_arm_commands_do_not_cancel_keyboard():
    n = node('TRAJECTORY')
    MotorIoNode._on_gripper(n, SimpleNamespace(data=True))
    MotorIoNode._on_command(n, SimpleNamespace(name=['joint_1'], position=[0.]))
    assert n._gripper_target == 1
    MotorIoNode._on_command(n, SimpleNamespace(name=['gripper_joint'], position=[n.config.gripper.open_rad]))
    assert n._gripper_target is None
    MotorIoNode._on_gripper(n, SimpleNamespace(data=True))
    assert n._gripper_target == 1


@pytest.mark.parametrize('mode', ['HOLD', 'TRAJECTORY', 'MANUAL_FREE'])
def test_periodic_update_applies_keyboard_including_arm_torque_off(mode):
    from time import monotonic
    n = node(mode)
    n._gravity_faulted = False
    n._gravity_enabled = False
    n._teaching_hold = False
    n._environment_updated_at = None
    n._gripper_closed = 0
    n._gripper_state_pub = MagicMock()
    n._last_command_time = monotonic()
    n._timed_out = False
    n.bus.read_snapshot.return_value = SimpleNamespace(joints={
        'gripper_joint': SimpleNamespace(position=n.config.gripper.open_rad)})
    MotorIoNode._on_gripper(n, SimpleNamespace(data=True))
    MotorIoNode._update(n)
    n._apply_keyboard_gripper.assert_called_once()
    n.bus.set_torque.assert_not_called()
