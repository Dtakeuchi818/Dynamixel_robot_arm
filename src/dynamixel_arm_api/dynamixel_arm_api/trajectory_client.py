"""teach、LeRobot、VLAから共通利用する同期型軌道API。"""
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectoryPoint
from dynamixel_arm_core.trajectory import Trajectory, JOINTS
from .client import ArmClient


class TrajectoryClient(ArmClient):
    """executeは完了まで待つ。状態受信とheartbeatは内部スレッドで処理する。"""
    def __init__(self, namespace='/follower', owner='trajectory_client'):
        super().__init__(namespace=namespace,owner=owner,joint_names=JOINTS)
        self._trajectory = ActionClient(self._node,FollowJointTrajectory,'execute_trajectory')
        self._active_goal = None

    def execute(self, data: Trajectory, timeout_sec=None, feedback=None):
        data.check_shape()
        if not self._trajectory.wait_for_server(timeout_sec=5.):
            raise TimeoutError('execute_trajectoryが見つかりません')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINTS)
        for t,q in zip(data.times,data.positions):
            point = JointTrajectoryPoint()
            point.positions = list(q)
            ns = round(t*1e9)
            point.time_from_start.sec,point.time_from_start.nanosec = divmod(ns,10**9)
            goal.trajectory.points.append(point)
        self._active_goal = self._wait_for_future(
            self._trajectory.send_goal_async(goal,feedback_callback=feedback),5.)
        if not self._active_goal.accepted:
            self._active_goal = None
            raise RuntimeError('軌道を拒否しました。サーバのログ・制御状態・軌道制約を確認してください')
        try:
            wrapped = self._wait_for_future(self._active_goal.get_result_async(),
                                           timeout_sec or data.times[-1]+15.)
            if wrapped.status != 4 or wrapped.result.error_code != 0:
                raise RuntimeError(wrapped.result.error_string)
            return wrapped.result
        except BaseException:
            self.cancel()
            raise
        finally:
            self._active_goal = None

    def cancel(self):
        active_goal = self._active_goal
        if active_goal is not None:
            self._wait_for_future(active_goal.cancel_goal_async(),3.)

    def _destroy_waitables(self):
        self._trajectory.destroy()

    def close(self):
        try:
            self.cancel()
        finally:
            super().close()
