"""実機へ接続せず監視失敗条件と外部goal制約を検証する。"""
from pathlib import Path
from time import monotonic
from types import SimpleNamespace
import pytest
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from dynamixel_arm_core import load_arm_config
from dynamixel_arm_control.trajectory_server import TrajectoryServer

CONFIG = Path(__file__).resolve().parents[2]/'dynamixel_arm_bringup/config/follower.example.yaml'


def fake_server(simulator=False):
    status = SimpleNamespace(faulted=False,mode='TRAJECTORY',control_owner='trajectory_executor',message='')
    arm = SimpleNamespace(status=lambda:status,observation=lambda **_:object())
    return SimpleNamespace(arm=arm,diagnostic_at=monotonic(),diagnostic_error='',
                           config=load_arm_config(CONFIG),parameter=lambda _:2.,
                           get_parameter=lambda _:SimpleNamespace(value=simulator))


def test_healthy_and_stale_diagnostics():
    server = fake_server()
    TrajectoryServer.check_health(server)
    for stamp in (None,monotonic()-3):
        server.diagnostic_at=stamp
        with pytest.raises(RuntimeError,match='診断'):
            TrajectoryServer.check_health(server)


def test_diagnostic_error_and_state_loss():
    server = fake_server()
    server.diagnostic_error='motor fault'
    with pytest.raises(RuntimeError,match='motor fault'):
        TrajectoryServer.check_health(server)
    server.diagnostic_error=''
    def stale(**_):
        raise TimeoutError('stale state')
    server.arm.observation=stale
    with pytest.raises(TimeoutError):
        TrajectoryServer.check_health(server)


def test_simulator_does_not_skip_state_or_ownership():
    server = fake_server(simulator=True)
    server.diagnostic_at=None
    TrajectoryServer.check_health(server)
    server.arm.status=lambda:SimpleNamespace(faulted=False,mode='HOLD',message='lost lease')
    with pytest.raises(RuntimeError,match='制御権'):
        TrajectoryServer.check_health(server)


def test_external_goal_rejects_velocities_and_absolute_time():
    server = fake_server()
    goal=FollowJointTrajectory.Goal()
    goal.trajectory.joint_names=[f'joint_{i}' for i in range(1,7)]
    for t,q in ((0,0.),(2,.1)):
        point=JointTrajectoryPoint(positions=[q]*6)
        point.time_from_start.sec=t
        goal.trajectory.points.append(point)
    assert TrajectoryServer.unpack(server,goal).times == (0.,2.)
    goal.trajectory.points[0].velocities=[0.]*6
    with pytest.raises(ValueError,match='positions'):
        TrajectoryServer.unpack(server,goal)
    goal.trajectory.points[0].velocities=[]
    goal.trajectory.header.stamp.sec=1
    with pytest.raises(ValueError,match='stamp'):
        TrajectoryServer.unpack(server,goal)


def test_gripper_transport_is_binary_and_requires_calibration():
    from dataclasses import replace
    from dynamixel_arm_core.gripper import GripperConfig
    server = fake_server()
    server.config = replace(server.config, gripper=GripperConfig(-.4, .7))
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = [f'joint_{i}' for i in range(1, 7)] + ['gripper_target']
    for t, closed in ((0, 0.), (2, 1.)):
        point = JointTrajectoryPoint(positions=[0.]*6+[closed])
        point.time_from_start.sec = t
        goal.trajectory.points.append(point)
    data = TrajectoryServer.unpack(server, goal)
    assert data.gripper_targets == (0, 1)
    server.config = replace(server.config, gripper=None)
    with pytest.raises(ValueError, match='gripper校正'):
        TrajectoryServer.unpack(server, goal)
    server.config = replace(server.config, gripper=GripperConfig(-.4, .7))
    goal.trajectory.points[1].positions[6] = .5
    with pytest.raises(ValueError, match='二値'):
        TrajectoryServer.unpack(server, goal)
    goal.trajectory.points[1].positions = [0.]*6
    with pytest.raises(ValueError, match='要素数'):
        TrajectoryServer.unpack(server, goal)
