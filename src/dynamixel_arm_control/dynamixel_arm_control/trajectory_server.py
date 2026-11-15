"""検査済み軌道だけをJTCへ送り、制御権・観測途絶・診断を監視する。"""
import math
from bisect import bisect_right
from copy import deepcopy
from sensor_msgs.msg import JointState
from threading import Lock
from time import monotonic, sleep

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from control_msgs.action import FollowJointTrajectory as FJT
from control_msgs.msg import JointTolerance
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from action_msgs.msg import GoalStatus
from trajectory_msgs.msg import JointTrajectory
from std_msgs.msg import Bool
from dynamixel_arm_api.client import ArmClient
from dynamixel_arm_core import load_arm_config
from dynamixel_arm_core.trajectory import Trajectory, JOINTS


class TrajectoryServer(Node):
    def __init__(self):
        super().__init__('trajectory_server')
        for name,value in [('config_file',''), ('state_timeout',1.0), ('start_tolerance',0.10),
                           ('path_tolerance',0.15), ('goal_tolerance',0.10),
                           ('goal_time_tolerance',5.0), ('acceleration_limit',2.0),
                           ('use_simulator',False)]:
            self.declare_parameter(name,value)
        for name in ('state_timeout','start_tolerance','path_tolerance','goal_tolerance',
                     'goal_time_tolerance','acceleration_limit'):
            value = self.parameter(name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name}は正の有限値にしてください')
        self.config = load_arm_config(self.get_parameter('config_file').value)
        if self.config.read_only or (not self.get_parameter('use_simulator').value
                                        and not self.config.torque_on_activate):
            raise RuntimeError('再生にはread_only=false, torque_on_activate=trueが必要です')
        self.arm = ArmClient(namespace=self.get_namespace(), owner='trajectory_executor',
                             state_topic='hardware/joint_states')
        self.busy = Lock()
        self.gripper_pub = self.create_publisher(JointState, 'commands/gripper', 10)
        self.output_enabled = False
        self.enable_pub = self.create_publisher(Bool,'trajectory_enable',1)
        self.create_timer(.05,lambda:self.enable_pub.publish(Bool(data=self.output_enabled)),
                          callback_group=ReentrantCallbackGroup())
        self.diagnostic_error = ''
        self.diagnostic_at = None
        group = ReentrantCallbackGroup()
        self.backend = ActionClient(self,FJT,'arm_controller/follow_joint_trajectory',callback_group=group)
        self.create_subscription(DiagnosticArray,'diagnostics',self.on_diagnostics,10,callback_group=group)
        qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.preview = self.create_publisher(JointTrajectory,'trajectory_preview',qos)
        self.server = ActionServer(self,FJT,'execute_trajectory',execute_callback=self.execute,
                                   goal_callback=self.goal, cancel_callback=lambda _:CancelResponse.ACCEPT,
                                   callback_group=group)

    def on_diagnostics(self,msg):
        self.diagnostic_at = monotonic()
        self.diagnostic_error = '; '.join(s.message for s in msg.status if s.level >= DiagnosticStatus.ERROR)
        for status in msg.status:
            values = {v.key:v.value for v in status.values}
            if values.get('torque_enabled') == 'False' or any(
                    k.endswith('.hardware_error') and v != '0' for k,v in values.items()):
                self.diagnostic_error = 'Torque OFFまたはモータ異常'

    def parameter(self,name):
        return float(self.get_parameter(name).value)

    def unpack(self,request):
        trajectory = request.trajectory
        with_gripper = tuple(trajectory.joint_names) == JOINTS + ('gripper_target',)
        if tuple(trajectory.joint_names) != JOINTS and not with_gripper:
            raise ValueError('6関節をjoint_1〜joint_6の順で指定してください')
        if with_gripper and self.config.gripper is None:
            raise ValueError('グリッパ軌道にはconfigのgripper校正が必要です（gripper.open_rad / closed_rad）')
        if trajectory.header.stamp.sec or trajectory.header.stamp.nanosec:
            raise ValueError('未来・過去の絶対時刻指定には未対応です。stamp=0にしてください')
        if any(p.velocities or p.accelerations or p.effort for p in trajectory.points):
            raise ValueError('外部入力はpositionsとtime_from_startだけを指定してください')
        if any(len(p.positions) != (7 if with_gripper else 6) for p in trajectory.points):
            raise ValueError('関節配列の要素数が不正です')
        data = Trajectory(tuple(p.time_from_start.sec+p.time_from_start.nanosec*1e-9
                                for p in trajectory.points),
                          tuple(tuple(p.positions[:6]) for p in trajectory.points),
                          gripper_positions=tuple(self.config.gripper.position(p.positions[6]) for p in trajectory.points)
                          if with_gripper and self.config.gripper is not None else (),
                          gripper_targets=tuple(p.positions[6] for p in trajectory.points) if with_gripper else ())
        data.validate(self.config,self.parameter('acceleration_limit'))
        return data

    def goal(self,request):
        if not self.busy.acquire(blocking=False):
            return GoalResponse.REJECT
        try:
            self.unpack(request)
        except (ValueError,KeyError) as exc:
            self.get_logger().error(str(exc))
            self.busy.release()
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute(self,handle):
        result = FJT.Result()
        backend_handle = None
        acquired = False
        try:
            data = self.unpack(handle.request)
            self.arm.wait_until_ready()
            self.arm.acquire_control()
            acquired = True
            # TRANSIENT_LOCALモードがrouterへ届くまで、まだバックエンドへ送らない。
            sleep(0.1)
            observed = self.arm.observation(max_age_sec=self.parameter('state_timeout')).position
            if any(abs(observed[n]-q) > self.parameter('start_tolerance')
                   for n,q in zip(JOINTS,data.positions[0])):
                raise ValueError('開始姿勢が一致しません。prepareで先頭姿勢へ移動してください')
            if not self.backend.wait_for_server(timeout_sec=5.):
                raise RuntimeError('arm_controller actionが見つかりません')
            goal = FJT.Goal()
            goal.trajectory = deepcopy(handle.request.trajectory)
            goal.trajectory.joint_names = list(JOINTS)
            for point in goal.trajectory.points:
                point.positions = list(point.positions[:6])
            velocity = data.velocities()
            for point,v in zip(goal.trajectory.points,velocity):
                point.velocities = list(v)
            goal.path_tolerance = [JointTolerance(name=n,position=self.parameter('path_tolerance')) for n in JOINTS]
            goal.goal_tolerance = [JointTolerance(name=n,position=self.parameter('goal_tolerance')) for n in JOINTS]
            deadline = self.parameter('goal_time_tolerance')
            goal.goal_time_tolerance.sec = int(deadline)
            goal.goal_time_tolerance.nanosec = int((deadline-int(deadline))*1e9)
            def feedback(message):
                if handle.is_active:
                    handle.publish_feedback(message.feedback)
            self.check_health()
            backend_handle = self.arm._wait_for_future(
                self.backend.send_goal_async(goal,feedback_callback=feedback),5.)
            if not backend_handle.accepted:
                raise RuntimeError('controllerが軌道を拒否しました')
            self.output_enabled = True
            self.preview.publish(goal.trajectory)
            started = monotonic()
            # 終点での開閉も実行する。可動域全体の移動時間を末尾に確保する。
            settle = 0.
            if data.gripper_targets:
                joint = next(j for j in self.config.joints if j.name == 'gripper_joint')
                settle = abs(self.config.gripper.closed_rad-self.config.gripper.open_rad) / min(joint.velocity_limit, joint.max_command_step*50.) + .2
            pending = backend_handle.get_result_async()
            end = monotonic()+data.times[-1]+deadline+settle+3.
            while not pending.done() or (data.gripper_targets and monotonic()-started < data.times[-1]+settle):
                if handle.is_cancel_requested:
                    self.disable_output()
                    self.arm._wait_for_future(backend_handle.cancel_goal_async(),2.)
                    result.error_string = 'キャンセルしました'
                    handle.canceled()
                    return result
                self.check_health()
                if pending.done() and (pending.result().status != GoalStatus.STATUS_SUCCEEDED or pending.result().result.error_code != 0):
                    raise RuntimeError(pending.result().result.error_string or '軌道実行失敗')
                if data.gripper_targets:
                    index = max(0, min(len(data.times)-1, bisect_right(data.times, monotonic()-started)-1))
                    command = JointState()
                    command.name = ['gripper_joint']
                    command.position = [self.config.gripper.position(data.gripper_targets[index])]
                    self.gripper_pub.publish(command)
                if monotonic() > end:
                    raise TimeoutError('軌道実行の応答が時間内に返りません')
                sleep(.02)
            wrapped = pending.result()
            result = wrapped.result
            if wrapped.status != GoalStatus.STATUS_SUCCEEDED or result.error_code != 0:
                raise RuntimeError(result.error_string or '軌道実行失敗')
            self.check_health()
            if data.gripper_targets and monotonic()-started < data.times[-1]:
                raise RuntimeError('アーム軌道が指定時間より早く終了しました')
            measured = self.arm.observation(max_age_sec=self.parameter('state_timeout')).position
            if any(abs(measured[n]-q)>self.parameter('goal_tolerance') for n,q in zip(JOINTS,data.positions[-1])):
                raise RuntimeError('実測終点が許容誤差を超えています')
            handle.succeed()
            return result
        except Exception as exc:
            self.disable_output()
            if backend_handle is not None and backend_handle.accepted:
                try:
                    self.arm._wait_for_future(backend_handle.cancel_goal_async(),2.)
                except Exception:
                    pass
            if acquired:
                try:
                    # fで制御権を取り消された実行の後処理から、手動調整をFAULTにしない。
                    status = self.arm.status()
                    if status.mode == 'TRAJECTORY' and status.control_owner == 'trajectory_executor':
                        self.arm.stop(str(exc))
                except Exception:
                    pass
            result.error_code = FJT.Result.PATH_TOLERANCE_VIOLATED
            result.error_string = str(exc)
            self.get_logger().error(str(exc))
            handle.abort()
            return result
        finally:
            self.disable_output()
            try:
                if acquired:
                    try:
                        self.arm.release_control()
                    except Exception as exc:
                        self.get_logger().warning(f'制御権返却: {exc}')
                        self.arm._token = ''
            finally:
                self.busy.release()

    def disable_output(self):
        # cancel/service応答待ちより先に実機への出力を閉じる。
        self.output_enabled = False
        self.enable_pub.publish(Bool(data=False))

    def check_health(self):
        status = self.arm.status()
        if status.faulted or status.mode != 'TRAJECTORY' or status.control_owner != 'trajectory_executor':
            raise RuntimeError('制御権を失いました: '+status.message)
        self.arm.observation(max_age_sec=self.parameter('state_timeout'))
        if not self.get_parameter('use_simulator').value:
            if self.diagnostic_at is None or monotonic()-self.diagnostic_at > 2.5:
                raise RuntimeError('実機診断が未受信または途絶しています')
            if self.diagnostic_error:
                raise RuntimeError(self.diagnostic_error)


def main():
    rclpy.init()
    node = TrajectoryServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.server.destroy()
        node.backend.destroy()
        node.arm.close()
        node.destroy_node()
        rclpy.try_shutdown()
