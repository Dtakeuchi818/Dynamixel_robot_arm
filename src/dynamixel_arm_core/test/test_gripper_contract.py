"""実測と意図の分離、旧形式互換、グリッパだけのトルク・電流制限。"""
from dataclasses import replace
from pathlib import Path
import pytest
from dynamixel_arm_core import load_arm_config
from dynamixel_arm_core.bus import DynamixelBus
from dynamixel_arm_core.control_table import CURRENT_LIMIT, GOAL_CURRENT, OPERATING_MODE, TORQUE_ENABLE
from dynamixel_arm_core.exceptions import SafetyViolationError
from dynamixel_arm_core.gripper import GripperConfig, binary
from dynamixel_arm_core.trajectory import Trajectory
from dynamixel_arm_core.transport import FakeTransport

CONFIG = Path(__file__).resolve().parents[3]/'runtime_configs/teaching_gripper.example.yaml'


def test_reverse_calibration_and_hysteresis():
    g = GripperConfig(.7, -.4)
    assert g.normalize(.7) == 0
    assert g.normalize(-.4) == 1
    assert binary(.5, 0) == 0 and binary(.5, 1) == 1
    assert binary(.7) == 1 and binary(.3, 1) == 0
    for a, b in ((0, 0), (float('nan'), 1)):
        with pytest.raises(ValueError):
            GripperConfig(a, b)


def test_contact_does_not_change_closed_intent_and_roundtrip():
    t = Trajectory((0., 2.), ((0.,)*6, (.01,)*6),
                   gripper_positions=(.1, .2), gripper_targets=(1, 1))
    assert t.to_dict()['version'] == 2
    assert Trajectory.from_dict(t.to_dict()) == t
    slow = t.scaled(.5)
    assert slow.times == (0., 4.) and slow.gripper_targets == (1, 1)
    t.validate(load_arm_config(CONFIG))
    old = Trajectory(t.times, t.positions)
    assert old.to_dict()['version'] == 1
    assert Trajectory.from_dict(old.to_dict()) == old


@pytest.mark.parametrize('positions,targets', [((0.,), (0, 1)), ((0., 0.), (.5, 1)),
                                                 ((float('nan'), 0.), (0, 1)), ((), (0, 1))])
def test_invalid_gripper_samples_rejected(positions, targets):
    with pytest.raises(ValueError):
        Trajectory((0., 1.), ((0.,)*6,)*2,
                   gripper_positions=positions, gripper_targets=targets).check_shape()


def bus():
    config = load_arm_config(CONFIG)
    transport = FakeTransport([j.motor_id for j in config.joints])
    transport.write(7, CURRENT_LIMIT.address, (100).to_bytes(2, 'little'))
    result = DynamixelBus(config, transport)
    result.connect()
    return result


def test_selective_torque_and_current_mode():
    b = bus()
    b.configure_gripper()
    assert b.transport.read(7, OPERATING_MODE.address, 1) == b'\x05'
    assert int.from_bytes(b.transport.read(7, GOAL_CURRENT.address, 2), 'little') == 40
    b.set_torque(True, names=['gripper_joint'])
    assert b.transport.read(7, TORQUE_ENABLE.address, 1) == b'\x01'
    assert all(b.transport.read(i, TORQUE_ENABLE.address, 1) == b'\x00' for i in range(1, 7))
    with pytest.raises(SafetyViolationError, match='Torque OFF'):
        b.configure_gripper()


def test_current_limit_and_readonly_guard_before_mode_write():
    b = bus()
    b.transport.write(7, CURRENT_LIMIT.address, (10).to_bytes(2, 'little'))
    with pytest.raises(SafetyViolationError, match='Current Limit'):
        b.configure_gripper()
    assert b.transport.read(7, OPERATING_MODE.address, 1) == b'\x00'
    b.config = replace(b.config, read_only=True)
    with pytest.raises(SafetyViolationError):
        b.set_torque(True, names=['gripper_joint'])
    with pytest.raises(SafetyViolationError):
        b.configure_gripper()
