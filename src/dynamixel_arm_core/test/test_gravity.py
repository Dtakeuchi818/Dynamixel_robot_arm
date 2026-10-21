"""重力の符号・下流重量・座標変換・電流制限とモード復元を検証する。"""
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
import yaml

from dynamixel_arm_core import load_arm_config
from dynamixel_arm_core.bus import DynamixelBus
from dynamixel_arm_core.control_table import CURRENT_LIMIT, GOAL_CURRENT, OPERATING_MODE, TORQUE_ENABLE
from dynamixel_arm_core.exceptions import ConfigurationError, SafetyViolationError
from dynamixel_arm_core.gravity import GravityModel, GravityController
from dynamixel_arm_core.transport import FakeTransport
from dynamixel_arm_core.types import ArmSnapshot, JointState

CONFIG = Path(__file__).resolve().parents[3] / 'runtime_configs/teaching_gravity.example.yaml'
XML = '''<robot name="test">
<link name="base"/>
<link name="arm"><inertial><origin xyz="0 0 .2"/><mass value="1"/></inertial></link>
<link name="tool"><inertial><origin xyz="0 0 .1"/><mass value="2"/></inertial></link>
<joint name="joint_2" type="revolute"><parent link="base"/><child link="arm"/><axis xyz="0 1 0"/></joint>
<joint name="tool_fixed" type="fixed"><parent link="arm"/><child link="tool"/><origin xyz="0 0 .3"/></joint>
</robot>'''


def setup_controller(tmp_path, **settings):
    arm = load_arm_config(CONFIG)
    joint = next(j for j in arm.joints if j.name == 'joint_2')
    arm = replace(arm, joints=(replace(joint, lower_limit=-4, upper_limit=4),))
    (tmp_path / 'arm.urdf').write_text(XML)
    raw = dict(model_calibrated=True, urdf_file='arm.urdf', joints={'joint_2': dict(
        torque_constant_nm_per_a=2., max_current_a=.1, current_ramp_a_per_s=.2,
        compensation_ratio=1., damping_nm_s=.1, **settings)})
    path = tmp_path / 'gravity.yaml'
    path.write_text(yaml.safe_dump(raw))
    return GravityController(path, arm), arm, raw, path


def snapshot(angle=1., **changes):
    state = JointState('joint_2', angle, 0., 0., 0., 25., 12.)
    return ArmSnapshot({'joint_2': replace(state, **changes)})


def test_gravity_includes_fixed_tool_and_pose():
    model = GravityModel(XML)
    assert model.torques({'joint_2': 0})['joint_2'] == pytest.approx(0)
    assert model.torques({'joint_2': np.pi / 2})['joint_2'] == pytest.approx(-9.81)
    assert model.torques({'joint_2': -.3})['joint_2'] == pytest.approx(9.81 * np.sin(.3))


def test_rotated_mount_and_gravity_direction():
    xml = XML.replace('<axis xyz="0 1 0"/>', '<origin rpy="1.5707963267948966 0 0"/><axis xyz="0 1 0"/>')
    # 回転軸が世界Zに一致するので重力トルクはゼロ。
    assert GravityModel(xml).torques({'joint_2': 1.})['joint_2'] == pytest.approx(0, abs=1e-12)
    assert GravityModel(XML, [0, 0, 9.81]).torques({'joint_2': 1.})['joint_2'] > 0


def test_branch_does_not_load_unrelated_joint():
    extra = '''<link name="branch"><inertial><origin xyz="0 0 10"/><mass value="100"/></inertial></link>
    <joint name="other" type="revolute"><parent link="base"/><child link="branch"/><axis xyz="0 1 0"/></joint>'''
    model = GravityModel(XML.replace('</robot>', extra + '</robot>'))
    assert model.torques({'joint_2': 1., 'other': 1.})['joint_2'] == pytest.approx(-9.81 * np.sin(1.))


@pytest.mark.parametrize('xml', [XML.replace('type="revolute"', 'type="prismatic"'), XML.replace('value="1"', 'value="nan"'), XML.replace('0 1 0', '0 0 0'), '<robot/>'])
def test_invalid_models_rejected(xml):
    with pytest.raises(ConfigurationError):
        GravityModel(xml)


def test_current_slew_saturation_direction_and_gear(tmp_path):
    controller, arm, _, _ = setup_controller(tmp_path)
    assert controller.currents(snapshot(), .02)['joint_2'] == pytest.approx(-.004)
    controller.previous['joint_2'] = -.1
    assert controller.currents(snapshot(), .02)['joint_2'] == pytest.approx(-.1)
    # 上限・rampを広げ、方向・減速比による換算を直接確認する。
    controller.settings['joint_2'].update(max_current_a=10, current_ramp_a_per_s=1000)
    controller.by_name['joint_2'] = replace(arm.joints[0], direction=-1, gear_ratio=2)
    assert controller.currents(snapshot(), .02)['joint_2'] == pytest.approx(9.81 * np.sin(1.) / 4)


@pytest.mark.parametrize('changes', [dict(hardware_error=1), dict(temperature=70), dict(velocity=float('nan'))])
def test_bad_state_stops_compensation(tmp_path, changes):
    controller, _, _, _ = setup_controller(tmp_path)
    with pytest.raises(SafetyViolationError):
        controller.currents(snapshot(**changes), .02)


def test_late_loop_and_out_of_range_rejected(tmp_path):
    controller, _, _, _ = setup_controller(tmp_path)
    for state, dt in ((snapshot(), .21), (snapshot(5.), .02), (replace(snapshot(), communication_ok=False), .02)):
        with pytest.raises(SafetyViolationError):
            controller.currents(state, dt)


@pytest.mark.parametrize('key,value', [('model_calibrated', False), ('urdf_file', 'missing.urdf')])
def test_unprepared_configuration_rejected(tmp_path, key, value):
    _, arm, raw, path = setup_controller(tmp_path)
    raw[key] = value
    path.write_text(yaml.safe_dump(raw))
    with pytest.raises(ConfigurationError):
        GravityController(path, arm)


def test_bus_current_mode_signed_write_and_restore(tmp_path):
    controller, arm, _, _ = setup_controller(tmp_path)
    transport = FakeTransport([2])
    transport.write(2, CURRENT_LIMIT.address, (100).to_bytes(2, 'little'))
    transport.write(2, OPERATING_MODE.address, b'\x03')
    bus = DynamixelBus(arm, transport)
    bus.configure_gravity_compensation(controller.settings)
    assert transport.read(2, OPERATING_MODE.address, 1) == b'\x00'
    bus.write_gravity_currents({'joint_2': -.05})
    raw = int.from_bytes(transport.read(2, GOAL_CURRENT.address, 2), 'little', signed=True)
    assert raw == -18
    with pytest.raises(SafetyViolationError):
        bus.write_gravity_currents({'joint_2': .11})
    transport.write(2, TORQUE_ENABLE.address, b'\x01')
    with pytest.raises(SafetyViolationError):
        bus.restore_gravity_modes()
    bus.set_torque(False)
    bus.restore_gravity_modes()
    assert transport.read(2, OPERATING_MODE.address, 1) == b'\x03'
    assert transport.read(2, GOAL_CURRENT.address, 2) == b'\x00\x00'


def test_bus_rejects_read_only_hardware_limit_and_residual_mode(tmp_path):
    controller, arm, _, _ = setup_controller(tmp_path)
    transport = FakeTransport([2])
    bus = DynamixelBus(arm, transport)
    with pytest.raises(SafetyViolationError):
        bus.configure_gravity_compensation(controller.settings)
    with pytest.raises(SafetyViolationError):
        bus.ensure_position_control()
    bus.config = replace(arm, read_only=True)
    with pytest.raises(SafetyViolationError):
        bus.configure_gravity_compensation(controller.settings)
