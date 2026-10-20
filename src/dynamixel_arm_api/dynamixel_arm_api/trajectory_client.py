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
        goal.trajectory.joint_names = list(JOINTS) + (['gripper_target'] if data.gripper_targets else [])
        for index,(t,q) in enumerate(zip(data.times,data.positions)):
            point = JointTrajectoryPoint()
            point.positions = list(q) + ([float(data.gripper_targets[index])] if data.gripper_targets else [])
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
                                           timeout_sec or data.times[-1]+60.)
            if wrapped.status != 4 or wrapped.result.error_code != 0:
                raise RuntimeError(wrapped.result.error_string)
            return wrapped.result
        except BaseException:
            self.cancel()
            raise
        finally:
            self._active_goal = None

    def set_gripper(self, closed: bool, seconds=1.):
        """アームを現在位置に保持して開閉する。把持位置への到達は成功条件にしない。"""
        if type(closed) is not bool:
            raise ValueError('closedはboolで指定してください')
        state = self.observation(max_age_sec=.3).position
        q = tuple(state[n] for n in JOINTS)
        self.execute(Trajectory((0., float(seconds)), (q, q),
                               gripper_positions=(state['gripper_joint'],)*2,
                               gripper_targets=(int(closed),)*2))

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
