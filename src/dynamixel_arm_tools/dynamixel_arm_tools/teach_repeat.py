"""実測記録、検査、プレビュー、開始姿勢への移動、再生を行うCLI。"""
import argparse
from bisect import bisect_right
import hashlib
import json
import math
from pathlib import Path
from time import monotonic
import yaml
from dynamixel_arm_core import load_arm_config
from dynamixel_arm_core.trajectory import Trajectory, JOINTS
from dynamixel_arm_core.trajectory_processing import resample_file, save_trajectory


def read(path):
    return Trajectory.from_dict(json.loads(Path(path).read_text()))


def confirm_record_overwrites(paths):
    """既存の保存先をまとめて確認。拒否・入力終了では記録を開始しない。"""
    existing = {Path(path) for path in paths if Path(path).exists()}
    if not existing:
        return existing
    print('次のファイルは既に存在します:')
    for path in sorted(existing):
        print(f'  {path}')
    try:
        answer = input('上書きして記録しますか？ [y/N]（OKでも承認）: ').strip().lower()
    except (EOFError, KeyboardInterrupt):
        answer = ''
    if answer not in ('y', 'yes', 'ok'):
        print('記録をキャンセルしました。既存ファイルは変更していません。')
        return None
    return existing


def record(args):
    processed = Path(args.file).with_name(Path(args.file).stem + '_interpolated.json')
    overwrite_paths = confirm_record_overwrites(
        [Path(args.file)] + ([processed] if args.interpolate else []))
    if overwrite_paths is None:
        return
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState

    if args.gripper and (not args.source_config or load_arm_config(args.source_config).gripper is None):
        raise ValueError('--gripperにはgripper校正を含む--source-configが必要です')
    mapping = yaml.safe_load(Path(args.mapping).read_text())['joints'] if args.mapping else {}
    rclpy.init()
    node = Node('teach_recorder')
    samples = []
    gripper = args.gripper
    started = None
    last_received = monotonic()
    last_stamp = None
    first_received = None
    failure = []
    def on_state(msg):
        nonlocal started,last_received,last_stamp,first_received
        try:
            if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
                raise ValueError('関節状態の配列不整合・重複です')
            stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            if last_stamp is not None and (stamp <= last_stamp or stamp-last_stamp > args.max_gap):
                raise ValueError('関節状態の時刻が逆転、重複、または欠落しています')
            source = dict(zip(msg.name,msg.position))
            values = []
            for name in JOINTS:
                item = mapping.get(name,{})
                values.append(float(item.get('direction',1))*float(item.get('scale',1))*
                              source[item.get('leader',name)]+float(item.get('offset',0)))
            if any(not math.isfinite(q) for q in values):
                raise ValueError('非有限の関節状態です')
            if started is None:
                started = stamp
                first_received = monotonic()
            point = dict(time=stamp-started,positions=values)
            if gripper:
                position, target = float(source['gripper_joint']), float(source['gripper_target'])
                if not math.isfinite(position) or target not in (0, 1):
                    raise ValueError('グリッパ実測角・二値目標が不正です')
                point.update(gripper_position=position, gripper_target=target)
            samples.append(point)
            last_received = monotonic()
            last_stamp = stamp
        except (ValueError,KeyError) as exc:
            failure.append(str(exc))
    node.create_subscription(JointState,args.topic,on_state,10)
    begin = monotonic()
    print(f'記録中: {args.topic} → {args.file}（Ctrl-Cで終了・保存）',flush=True)
    try:
        while rclpy.ok() and not failure:
            rclpy.spin_once(node,timeout_sec=.05)
            if first_received is None:
                if monotonic()-begin > args.wait_timeout:
                    failure.append('最初の関節状態を受信できませんでした')
            else:
                if monotonic()-last_received > args.max_gap:
                    failure.append('関節状態の受信が途絶しました')
                if args.duration and monotonic()-first_received >= args.duration:
                    break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if failure:
        raise ValueError(failure[0]+'。記録を保存しません')
    data = Trajectory.from_dict(dict(version=2 if gripper else 1,units='rad',joint_names=JOINTS,points=samples))
    raw = data.to_dict()
    raw['metadata'] = dict(source_topic=args.topic,mapping=args.mapping,
                           source_config_sha256=hashlib.sha256(Path(args.source_config).read_bytes()).hexdigest()
                           if args.source_config else None)
    if gripper:
        config = load_arm_config(args.source_config)
        raw['metadata']['gripper_calibration'] = dict(open_rad=config.gripper.open_rad, closed_rad=config.gripper.closed_rad)
        raw['metadata']['gripper_mode'] = args.gripper_mode
    save_trajectory(data, args.file, raw['metadata'], overwrite=Path(args.file) in overwrite_paths)
    print(f'{len(samples)}点、{data.times[-1]:.3f}秒を保存しました')
    if args.interpolate:
        try:
            result = resample_file(args.file, processed, args.resample_dt,
                                   overwrite=processed in overwrite_paths)
        except (ValueError, OSError) as exc:
            raise ValueError(f'生データは{args.file}に保存済みです。補間ファイル生成失敗: {exc}') from exc
        print(f'補間済み: {processed}（{len(result.times)}点）')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command',required=True)
    rec = sub.add_parser('record')
    rec.add_argument('file')
    rec.add_argument('--interpolate', action='store_true', help='終了後に別の補間済みJSONを保存')
    rec.add_argument('--resample-dt', type=float, default=.02, help='補間周期[秒]、1 ms以上')
    rec.add_argument('--gripper-mode', choices=['keyboard', 'manual'], default='keyboard')
    rec.add_argument('--gripper', action='store_true', help='teaching_statesのグリッパ実測・目標も保存')
    rec.add_argument('--topic',default='/leader/joint_states')
    rec.add_argument('--duration',type=float,default=0.)
    rec.add_argument('--max-gap',type=float,default=.5)
    rec.add_argument('--wait-timeout',type=float,default=5.)
    rec.add_argument('--mapping')
    rec.add_argument('--source-config')
    res = sub.add_parser('resample', help='teach/LeRobot共通JSONから補間済みファイルを生成（ROS不要）')
    res.add_argument('file')
    res.add_argument('output')
    res.add_argument('--resample-dt', type=float, default=.02)
    for command in ('validate','preview','prepare','repeat'):
        p = sub.add_parser(command)
        p.add_argument('file')
        p.add_argument('--config',required=True)
        p.add_argument('--speed',type=float,default=1.)
        p.add_argument('--acceleration-limit',type=float,default=2.)
        p.add_argument('--namespace',default='/follower')
        if command == 'prepare':
            p.add_argument('--seconds',type=float,default=5.)
    args = parser.parse_args()
    try:
        if args.command == 'resample' or (args.command == 'record' and args.interpolate):
            if not math.isfinite(args.resample_dt) or args.resample_dt < .001:
                raise ValueError('再サンプル周期は1 ms以上の有限値にしてください')
        if args.command == 'resample':
            data = resample_file(args.file, args.output, args.resample_dt)
            print(f'補間済み: {args.output}（{len(data.times)}点 / {data.times[-1]:.3f}秒）')
            return
        if args.command == 'record':
            if (not math.isfinite(args.max_gap) or args.max_gap <= 0 or not math.isfinite(args.duration)
                    or args.duration < 0 or not math.isfinite(args.wait_timeout) or args.wait_timeout <= 0):
                raise ValueError('max-gapとwait-timeoutは正値、durationは0以上の有限値にしてください')
            record(args)
            return
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from sensor_msgs.msg import JointState
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from dynamixel_arm_api.trajectory_client import TrajectoryClient

        data = read(args.file).scaled(args.speed)
        config = load_arm_config(args.config)
        if args.command == 'prepare':
            with TrajectoryClient(args.namespace) as arm:
                arm.wait_until_ready()
                observed = arm.observation(max_age_sec=.3).position
                data = Trajectory((0.,args.seconds),(tuple(observed[n] for n in JOINTS),data.positions[0]))
                data.validate(config,args.acceleration_limit)
                arm.execute(data)
            return
        data.validate(config,args.acceleration_limit)
        if args.command == 'validate':
            print(f'検査OK: {len(data.times)}点 / {data.times[-1]:.3f}秒')
        elif args.command == 'preview':
            rclpy.init()
            node = Node('trajectory_preview_cli',namespace=args.namespace)
            pub = node.create_publisher(JointTrajectory,'trajectory_preview',
                                       QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
            msg = JointTrajectory(joint_names=list(JOINTS))
            for t,q,v in zip(data.times,data.positions,data.velocities()):
                point = JointTrajectoryPoint(positions=list(q),velocities=list(v))
                ns = round(t*1e9)
                point.time_from_start.sec,point.time_from_start.nanosec=divmod(ns,10**9)
                msg.points.append(point)
            # 保存点をそのまま使用する。点の間は直前の角度を保持し、補間しない。
            state_pub = node.create_publisher(JointState,'preview/joint_states',10)
            started = monotonic()
            def publish_preview():
                index = max(0, bisect_right(data.times, monotonic()-started)-1)
                state = JointState()
                state.header.stamp = node.get_clock().now().to_msg()
                # 保存形式に含まれないグリッパーは表示用にゼロ固定。
                state.name = list(JOINTS) + ['gripper_joint']
                state.position = list(data.positions[index]) + [data.gripper_positions[index] if data.gripper_positions else 0.]
                state_pub.publish(state)
            node.create_timer(.005,publish_preview)
            # 経路表示の再配信と姿勢再生の時刻は独立させる。
            node.create_timer(.5,lambda:pub.publish(msg))
            print('プレビュー再生中（補間なし・1回再生後は終点を保持）。モータは動きません。Ctrl-Cで終了。',flush=True)
            try:
                rclpy.spin(node)
            except KeyboardInterrupt:
                pass
            finally:
                node.destroy_node()
                rclpy.try_shutdown()
        else:
            with TrajectoryClient(args.namespace) as arm:
                arm.execute(data)
            print('再生成功: 実測終点の許容誤差を確認しました')
    except (ValueError,KeyError,RuntimeError,TimeoutError,OSError) as exc:
        parser.exit(1,f'エラー: {exc}\n')


if __name__ == '__main__':
    main()
