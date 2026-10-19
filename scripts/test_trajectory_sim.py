#!/usr/bin/env python3
"""起動済み専用シミュレータでのみ実行する結合テスト。実機ノードがあれば拒否。"""
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread
from time import monotonic, sleep
import json
import subprocess

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from dynamixel_arm_api.trajectory_client import TrajectoryClient
from dynamixel_arm_core import load_arm_config
from dynamixel_arm_core.trajectory import Trajectory, JOINTS

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT/'src/dynamixel_arm_bringup/config/follower.example.yaml'


def main():
    with TrajectoryClient() as arm:
        arm.wait_until_ready(10.)
        deadline = monotonic()+5.
        nodes = []
        while monotonic() < deadline:
            nodes = arm._node.get_node_names_and_namespaces()
            if ('joint_command_simulator','/follower') in nodes:
                break
            sleep(.1)
        assert ('joint_command_simulator','/follower') in nodes, '専用シミュレータが必要です'
        assert ('motor_io','/follower') not in nodes, '実機ノードが存在します。テストを拒否します'
        if arm.status().faulted:
            arm.recover()
            sleep(.2)
        q = tuple(arm.observation(.3).position[n] for n in JOINTS)
        end = tuple(x+.04 if i == 0 else x for i,x in enumerate(q))
        data = Trajectory((0.,1.,2.),(q,end,q))
        arm.execute(data)
        assert max(abs(arm.observation(.3).position[n]-x) for n,x in zip(JOINTS,q))<.03
        print('PASS: 正常実行・実測終点')
        # 形状が正しくても加速度制約を超えるgoalはサーバで拒否。
        try:
            arm.execute(Trajectory((0.,.001),(q,end)))
        except RuntimeError:
            pass
        else:
            raise AssertionError('速度超過を受理しました')
        print('PASS: 不正な速度のgoal拒否')
        # 記録をCLIで保存し、同じAPIで再生。
        with TemporaryDirectory(prefix='dxl-teach-') as tmp:
            output = Path(tmp)/'record.json'
            subprocess.run(['ros2','run','dynamixel_arm_tools','teach_repeat','record',str(output),
                            '--topic','/follower/joint_states','--duration','1.5','--max-gap','1.0'],check=True)
            recorded = Trajectory.from_dict(json.loads(output.read_text()))
            recorded.validate(load_arm_config(CONFIG))
            arm.execute(recorded)
            print('PASS: 実測記録・JSON読込・再生')
        # 長い軌道の実行中に別goalが拒否され、キャンセルでHOLDへ戻る。
        errors = []
        def run():
            try:
                arm.execute(Trajectory((0.,5.),(q,end)))
            except RuntimeError as exc:
                errors.append(str(exc))
        worker = Thread(target=run)
        worker.start()
        sleep(.5)
        request = FollowJointTrajectory.Goal()
        request.trajectory.joint_names = list(JOINTS)
        for t,pos in ((0,q),(5,end)):
            point = JointTrajectoryPoint(positions=list(pos))
            point.time_from_start.sec=t
            request.trajectory.points.append(point)
        second = arm._wait_for_future(arm._trajectory.send_goal_async(request),3.)
        assert not second.accepted, '同時実行が受理されました'
        arm.cancel()
        worker.join(5.)
        assert not worker.is_alive() and errors
        sleep(.2)
        assert arm.status().mode == 'HOLD'
        print('PASS: 同時実行拒否・キャンセル・HOLD')
        # 開始点をずらした、制約内の軌道。動かずABORTED/FAULTになる。
        observed = tuple(arm.observation(.3).position[n] for n in JOINTS)
        wrong = tuple(x+.2 if i == 0 else x for i,x in enumerate(observed))
        try:
            arm.execute(Trajectory((0.,5.),(wrong,observed)))
        except RuntimeError as exc:
            assert '開始姿勢' in str(exc)
        else:
            raise AssertionError('始点不一致を受理しました')
        sleep(.2)
        assert arm.status().faulted
        assert max(abs(arm.observation(.3).position[n]-x) for n,x in zip(JOINTS,observed))<.03
        arm.recover()
        sleep(.2)
        print('PASS: 始点不一致・無移動・FAULT・復旧')
        # 実行中にoperator stop。バックエンドが成功しても外部成功にしない。
        errors.clear()
        q = tuple(arm.observation(.3).position[n] for n in JOINTS)
        worker = Thread(target=run)
        worker.start()
        sleep(.5)
        arm.stop('integration test')
        worker.join(5.)
        assert not worker.is_alive() and errors
        assert arm.status().faulted
        arm.recover()
        print('PASS: 実行中stop・異常中断')


if __name__ == '__main__':
    main()
