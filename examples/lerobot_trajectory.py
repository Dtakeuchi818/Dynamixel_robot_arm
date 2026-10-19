"""ROS環境を読み込んで実行。policy_action_chunkを実際のポリシー出力に置換する。"""
from dynamixel_arm_api.trajectory_client import TrajectoryClient
from dynamixel_arm_core.trajectory import JOINTS, Trajectory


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
    with TrajectoryClient('/follower') as arm:
        arm.wait_until_ready()
        state = arm.observation(max_age_sec=0.3)
        current = [state.position[n] for n in JOINTS]
        # 動作例: 第1関節を+0.02 rad、元へ戻す。実際はポリシーの出力で置換。
        target = [q+(0.02 if i == 0 else 0.) for i,q in enumerate(current)]
        execute_action_chunk(arm,[target,current],sample_period_sec=1.,transition_sec=1.)


if __name__ == '__main__':
    main()
