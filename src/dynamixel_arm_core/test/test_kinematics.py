import math

import pytest

from dynamixel_arm_core.exceptions import ConfigurationError, SafetyViolationError
from dynamixel_arm_core.kinematics import ForwardKinematics


XML = '''
<robot name="test">
  <link name="base_link"/><link name="link_1"/><link name="leader_tool0"/>
  <joint name="joint_1" type="revolute">
    <parent link="base_link"/><child link="link_1"/><axis xyz="0 0 1"/>
  </joint>
  <joint name="tool0_fixed" type="fixed">
    <parent link="link_1"/><child link="leader_tool0"/><origin xyz="1 0 0"/>
  </joint>
</robot>
'''


def test_tool0_position_follows_urdf_chain_and_accepts_prefixed_link():
    model = ForwardKinematics(XML)
    assert model.root_link == 'base_link'
    assert model.target_link == 'leader_tool0'
    assert model.joint_names == ('joint_1',)
    assert model.position({'joint_1': 0.0}) == pytest.approx((1.0, 0.0, 0.0))
    assert model.position({'joint_1': math.pi / 2}) == pytest.approx((0.0, 1.0, 0.0))


def test_tool0_position_rejects_missing_joint_angle():
    with pytest.raises(SafetyViolationError):
        ForwardKinematics(XML).position({})


def test_tool0_link_must_be_unique():
    duplicate = XML.replace('<link name="leader_tool0"/>',
                            '<link name="leader_tool0"/><link name="tool0"/>')
    with pytest.raises(ConfigurationError):
        ForwardKinematics(duplicate)
