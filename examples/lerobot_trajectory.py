"""ROS環境を読み込んで実行。policy_action_chunkを実際のポリシー出力に置換する。"""
import argparse
import json
from pathlib import Path
from dynamixel_arm_core.trajectory import JOINTS, Trajectory
from dynamixel_arm_core.trajectory_processing import trajectory_from_actions, save_trajectory_pair


def save_action_chunk(positions_rad, raw_path, processed_path, sample_period_sec=0.1,
                      resample_dt=0.02, *, times=None, chunk_id=None):
    """予測だけを保存。実測始点との接続やモータ実行は行わない。"""
    data = trajectory_from_actions(positions_rad, sample_period_sec, times=times)
    return save_trajectory_pair(data, raw_path, processed_path, resample_dt,
                                metadata=dict(source='lerobot', chunk_id=chunk_id,
                                              sample_period_sec=sample_period_sec if times is None else None))


def execute_action_chunk(arm, positions_rad, sample_period_sec=0.1, transition_sec=0.5):
    """絶対関節角[N,6]を実測始点から接続。制約違反はサーバが拒否する。"""
    current = arm.observation(max_age_sec=0.3).position
    rows = tuple(tuple(float(q) for q in row) for row in positions_rad)
    if not rows:
        raise ValueError('空のaction chunkです')
    if sample_period_sec <= 0 or transition_sec <= 0:
        raise ValueError('周期と接続時間は正値にしてください')
    trajectory = Trajectory(
        (0.,)+tuple(transition_sec+i*sample_period_sec for i in range(len(rows))),
        (tuple(current[n] for n in JOINTS),)+rows)
    return arm.execute(trajectory)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--actions-json', help='絶対関節角radの[N,6] JSON。指定時は保存のみ')
    parser.add_argument('--raw-file')
    parser.add_argument('--processed-file')
    parser.add_argument('--sample-period', type=float, default=.1)
    parser.add_argument('--resample-dt', type=float, default=.02)
    args = parser.parse_args()
    if args.actions_json:
        if not args.raw_file or not args.processed_file:
            parser.error('--actions-jsonには--raw-fileと--processed-fileが必要です')
        try:
            save_action_chunk(json.loads(Path(args.actions_json).read_text()),
                              args.raw_file, args.processed_file, args.sample_period, args.resample_dt)
        except (ValueError, OSError, TypeError) as exc:
            parser.exit(1, f'保存失敗（生データが保存済みの場合は保持）: {exc}\n')
        print(f'保存しました: {args.raw_file}, {args.processed_file}')
        return
    if args.raw_file or args.processed_file:
        parser.error('ファイル保存には--actions-jsonを指定してください')
    from dynamixel_arm_api.trajectory_client import TrajectoryClient
    with TrajectoryClient('/follower') as arm:
        arm.wait_until_ready()
        state = arm.observation(max_age_sec=0.3)
        current = [state.position[n] for n in JOINTS]
        # 動作例: 第1関節を+0.02 rad、元へ戻す。実際はポリシーの出力で置換。
        target = [q+(0.02 if i == 0 else 0.) for i,q in enumerate(current)]
        execute_action_chunk(arm,[target,current],sample_period_sec=1.,transition_sec=1.)


if __name__ == '__main__':
    main()
