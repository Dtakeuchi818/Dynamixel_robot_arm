"""FakeTransportで教示ループ、ON/OFF、異常停止を検証する。"""
from dataclasses import replace
from pathlib import Path
from time import monotonic
from types import MethodType, SimpleNamespace
from unittest.mock import MagicMock

import pytest
import yaml

from dynamixel_arm_core import load_arm_config
from dynamixel_arm_core.bus import DynamixelBus
from dynamixel_arm_core.control_table import CURRENT_LIMIT, OPERATING_MODE, PRESENT_POSITION, GOAL_CURRENT, TORQUE_ENABLE
from dynamixel_arm_core.gravity import GravityController
from dynamixel_arm_core.transport import FakeTransport
from dynamixel_arm_driver.motor_io_node import MotorIoNode


def node(tmp_path):
    arm = load_arm_config(Path(__file__).resolve().parents[3] / 'runtime_configs/teaching_gravity.example.yaml')
    joint = next(j for j in arm.joints if j.name == 'joint_2')
    arm = replace(arm, joints=(joint,))
    xml = '''<robot name="arm"><link name="base"/>
    <link name="arm"><inertial><origin xyz="0 0 .2"/><mass value="1"/></inertial></link>
    <joint name="joint_2" type="revolute"><parent link="base"/><child link="arm"/><axis xyz="0 1 0"/></joint></robot>'''
    (tmp_path / 'arm.urdf').write_text(xml)
    (tmp_path / 'gravity.yaml').write_text(yaml.safe_dump(dict(
        model_calibrated=True, urdf_file='arm.urdf', joints=dict(joint_2=dict(
            torque_constant_nm_per_a=1., max_current_a=.1, current_ramp_a_per_s=1.)))))
    n = MagicMock(spec=MotorIoNode)
    n.config = arm
    n._teaching = 'manual'
    n._gravity = GravityController(tmp_path / 'gravity.yaml', arm)
    n._gravity_enabled = False
    n._gravity_faulted = False
    n._torque_enabled = False
    n._last_applied = {}
    n._environment_updated_at = None
    n._control_status_index = 0
    n._gripper_target = None
    transport = FakeTransport([2])
    transport.write(2, OPERATING_MODE.address, b'\x03')
    transport.write(2, CURRENT_LIMIT.address, (100).to_bytes(2, 'little'))
    transport.write(2, PRESENT_POSITION.address, (2400).to_bytes(4, 'little'))
    n.bus = DynamixelBus(arm, transport)
    for method in ('_enable_gravity', '_disable_gravity'):
        setattr(n, method, MethodType(getattr(MotorIoNode, method), n))
    MotorIoNode._connect_safely(n)
    return n


def read(n, register):
    return int.from_bytes(n.bus.transport.read(2, register.address, register.length), 'little', signed=True)


def toggle(n, enabled):
    return MotorIoNode._set_gravity(n, SimpleNamespace(data=enabled), SimpleNamespace(success=False, message=''))


def test_default_off_then_service_on_loop_and_off_restores(tmp_path):
    n = node(tmp_path)
    assert not n._gravity_enabled
    assert read(n, TORQUE_ENABLE) == 0
    assert read(n, OPERATING_MODE) == 3
    assert toggle(n, True).success
    assert read(n, OPERATING_MODE) == 0
    assert read(n, GOAL_CURRENT) == 0
    assert read(n, TORQUE_ENABLE) == 1
    n._gravity_updated_at = monotonic() - .02
    MotorIoNode._update(n)
    assert read(n, GOAL_CURRENT) < 0
    assert toggle(n, False).success
    assert read(n, TORQUE_ENABLE) == 0
    assert read(n, GOAL_CURRENT) == 0
    assert read(n, OPERATING_MODE) == 3
    assert toggle(n, True).success


def test_late_loop_stops_and_latches_without_automatic_restart(tmp_path):
    n = node(tmp_path)
    assert toggle(n, True).success
    n._gravity_updated_at = monotonic() - 1.
    MotorIoNode._update(n)
    assert n._gravity_faulted
    assert not n._gravity_enabled
    assert read(n, TORQUE_ENABLE) == 0
    assert not toggle(n, True).success
    n.bus.read_snapshot = MagicMock()
    MotorIoNode._update(n)
    n.bus.read_snapshot.assert_not_called()


def test_failed_stop_stops_periodic_traffic_for_watchdog(tmp_path):
    n = node(tmp_path)
    assert toggle(n, True).success
    from dynamixel_arm_core.exceptions import CommunicationError
    n.bus.set_torque = MagicMock(side_effect=CommunicationError('disconnected'))
    assert not toggle(n, False).success
    assert n._gravity_faulted
    n.bus.read_snapshot = MagicMock()
    n.bus.read_control_status = MagicMock()
    MotorIoNode._update(n)
    MotorIoNode._read_control_status(n)
    n.bus.read_snapshot.assert_not_called()
    n.bus.read_control_status.assert_not_called()


def test_unconfigured_service_rejected_and_startup_parameters_immutable(tmp_path):
    n = node(tmp_path)
    n._gravity = None
    assert not toggle(n, True).success
    response = MotorIoNode._set_recording_parameters(n, [SimpleNamespace(name='gravity_compensation')])
    assert not response.successful


def test_silently_rejected_torque_off_keeps_watchdog_armed(tmp_path):
    n = node(tmp_path)
    assert toggle(n, True).success
    n.bus.set_torque = MagicMock()  # 送信成功に見えても実機はONのまま
    n.bus.clear_watchdog = MagicMock()
    assert not toggle(n, False).success
    assert n._gravity_faulted
    n.bus.clear_watchdog.assert_not_called()
