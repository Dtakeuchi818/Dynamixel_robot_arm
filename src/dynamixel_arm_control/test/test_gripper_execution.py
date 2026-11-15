"""DDS・実機を使わず、軌道と開閉イベントの実行・中断を通して検証する。"""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock
from control_msgs.action import FollowJointTrajectory
from dynamixel_arm_control.trajectory_server import TrajectoryServer
from dynamixel_arm_core import load_arm_config
from dynamixel_arm_core.gripper import GripperConfig
from dynamixel_arm_core.trajectory import Trajectory

CONFIG = Path(__file__).resolve().parents[2]/'dynamixel_arm_bringup/config/follower.example.yaml'


def run(monkeypatch, cancel_at=None, backend_error=False, control_mode='TRAJECTORY'):
    clock = [0.]
    monkeypatch.setattr('dynamixel_arm_control.trajectory_server.monotonic', lambda:clock[0])
    monkeypatch.setattr('dynamixel_arm_control.trajectory_server.sleep', lambda duration:clock.__setitem__(0, clock[0]+duration))
    data = Trajectory((0., 1., 2.), ((0.,)*6,)*3,
                      gripper_positions=(-.4, .2, .2), gripper_targets=(0, 1, 0))
    server = MagicMock(spec=TrajectoryServer)
    server.config = replace(load_arm_config(CONFIG), gripper=GripperConfig(-.4, .7))
    server.parameter.return_value = 2.
    server.unpack.return_value = data
    server.arm = MagicMock()
    server.arm.status.return_value = SimpleNamespace(
        mode=control_mode, control_owner='trajectory_executor' if control_mode == 'TRAJECTORY' else '')
    server.arm.observation.return_value = SimpleNamespace(position={f'joint_{i}':0. for i in range(1,7)})
    server.arm._wait_for_future.side_effect = lambda future, timeout:future
    result = FollowJointTrajectory.Result()
    if backend_error:
        result.error_code = -1
        result.error_string = 'backend failed'
    wrapped = SimpleNamespace(status=6 if backend_error else 4, result=result)
    pending = SimpleNamespace(done=lambda:True, result=lambda:wrapped)
    backend = MagicMock()
    backend.accepted = True
    backend.get_result_async.return_value = pending
    server.backend = MagicMock()
    server.backend.send_goal_async.return_value = backend
    server.gripper_pub = MagicMock()
    server.busy = MagicMock()
    server.preview = MagicMock()
    class Handle:
        is_active = True
        @property
        def is_cancel_requested(self):
            return cancel_at is not None and clock[0] >= cancel_at
    handle = Handle()
    handle.request = FollowJointTrajectory.Goal()
    handle.succeed = MagicMock()
    handle.abort = MagicMock()
    handle.canceled = MagicMock()
    TrajectoryServer.execute(server, handle)
    return server, handle


def test_final_open_event_runs_and_backend_stays_six_axes(monkeypatch):
    server, handle = run(monkeypatch)
    handle.succeed.assert_called_once()
    values = [call.args[0].position[0] for call in server.gripper_pub.publish.call_args_list]
    assert values[0] == -.4 and .7 in values and values[-1] == -.4
    goal = server.backend.send_goal_async.call_args.args[0]
    assert goal.trajectory.joint_names == [f'joint_{i}' for i in range(1,7)]
    server.arm.release_control.assert_called_once()


def test_cancel_does_not_run_future_open_event(monkeypatch):
    server, handle = run(monkeypatch, cancel_at=1.5)
    handle.canceled.assert_called_once()
    handle.succeed.assert_not_called()
    values = [call.args[0].position[0] for call in server.gripper_pub.publish.call_args_list]
    assert .7 in values and values[-1] == .7
    server.disable_output.assert_called()


def test_failed_backend_stops_before_sending_gripper_events(monkeypatch):
    server, handle = run(monkeypatch, backend_error=True)
    handle.abort.assert_called_once()
    server.arm.stop.assert_called_once()
    server.gripper_pub.publish.assert_not_called()


def test_interrupted_trajectory_cleanup_preserves_manual_state(monkeypatch):
    server, handle = run(monkeypatch, backend_error=True, control_mode='MANUAL_FREE')
    handle.abort.assert_called_once()
    server.arm.stop.assert_not_called()
    server.gripper_pub.publish.assert_not_called()
