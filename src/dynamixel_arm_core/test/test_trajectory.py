"""実行前に危険な軌道を拒否し、時間倍率と補間制約が一致することを検証。"""
import math
from pathlib import Path
import pytest
from dynamixel_arm_core import load_arm_config
from dynamixel_arm_core.trajectory import Trajectory, JOINTS

CONFIG = Path(__file__).resolve().parents[2]/'dynamixel_arm_bringup/config/follower.example.yaml'

def trajectory():
    return Trajectory((0.,2.,4.),((0.,)*6,(.1,)*6,(0.,)*6))

def test_round_trip_and_limits():
    t=trajectory()
    assert Trajectory.from_dict(t.to_dict()) == t
    assert t.validate(load_arm_config(CONFIG)) == [(0.,)*6]*3
    assert t.scaled(.5).times == (0.,4.,8.)

@pytest.mark.parametrize('times,positions',[
    ((0.,0.),((0.,)*6,)*2),
    ((1.,2.),((0.,)*6,)*2),
    ((0.,float('nan')),((0.,)*6,)*2),
    ((0.,1.),((0.,)*5,)*2),
    ((0.,1.),((0.,)*6,(float('inf'),)*6)),
])
def test_bad_shape(times,positions):
    with pytest.raises(ValueError):
        Trajectory(times,positions).check_shape()

def test_reject_limits_and_fast_motion():
    c=load_arm_config(CONFIG)
    with pytest.raises(ValueError,match='可動域'):
        Trajectory((0.,100.),((0.,)*6,(4.,)*6)).validate(c)
    with pytest.raises(ValueError,match='速度|加速度'):
        trajectory().scaled(100).validate(c)

def test_cubic_peak_velocity_exceeds_average():
    # 平均0.5 rad/sは上限内だが、端点速度0の3次補間ピーク0.75は上限外。
    c=load_arm_config(CONFIG)
    with pytest.raises(ValueError,match='速度'):
        Trajectory((0.,1.),((0.,)*6,(.5,)*6)).validate(c,100.)

def test_reverse_and_monotonic_velocity():
    t=Trajectory((0.,1.,2.,3.),((0.,)*6,(.1,)*6,(.2,)*6,(.1,)*6))
    v=t.validate(load_arm_config(CONFIG))
    assert v[0] == v[-1] == v[2] == (0.,)*6
    assert v[1] == (.1,)*6

@pytest.mark.parametrize('speed',[0,-1,float('nan'),float('inf')])
def test_bad_speed(speed):
    with pytest.raises(ValueError):
        trajectory().scaled(speed)

@pytest.mark.parametrize('times',[(0.,.0001),(0.,3601.)])
def test_reject_unrepresentable_or_excessive_duration(times):
    with pytest.raises(ValueError):
        Trajectory(times,((0.,)*6,)*2).check_shape()

@pytest.mark.parametrize('key,value',[
    ('velocity_limit',float('nan')),('velocity_limit',-1.),
    ('max_command_step',float('inf')),('max_command_step',0.),
    ('lower_limit_deg',float('nan')),('gear_ratio',float('inf')),
])
def test_invalid_joint_limits(key,value):
    from dynamixel_arm_core.configuration import _parse_joint
    from dynamixel_arm_core.exceptions import ConfigurationError
    import yaml
    raw=yaml.safe_load(CONFIG.read_text())['joints'][0]
    raw[key]=value
    with pytest.raises(ConfigurationError):
        _parse_joint(raw,0)
