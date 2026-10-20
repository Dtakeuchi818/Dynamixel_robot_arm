"""ROSに依存しない予測軌道の変換、Hermite再サンプル、JSON保存。"""
from bisect import bisect_right, bisect_left
import hashlib
import json
import math
from pathlib import Path

from .trajectory import Trajectory


def trajectory_from_actions(positions_rad, sample_period_sec=0.1, *, times=None):
    """逆正規化済みの絶対関節角[N,6]。times指定時は先頭0の秒列。"""
    rows = tuple(tuple(float(q) for q in row) for row in positions_rad)
    if times is None:
        if not math.isfinite(sample_period_sec) or sample_period_sec <= 0:
            raise ValueError('出力周期は正の有限値にしてください')
        times = tuple(i * sample_period_sec for i in range(len(rows)))
    data = Trajectory(tuple(float(t) for t in times), rows)
    data.check_shape()
    return data


def resample_trajectory(data, dt=0.02):
    """既存の単調Hermite曲線を評価。端点とグリッパ切替時刻を保持する。"""
    data.check_shape()
    if not math.isfinite(dt) or dt < 0.001:
        raise ValueError('再サンプル周期は1 ms以上の有限値にしてください')
    duration = data.times[-1]
    if duration / dt > 1_000_000:
        raise ValueError('再サンプル点数が多すぎます（上限100万点）')
    anchors = [0., duration]
    if data.gripper_targets:
        anchors += [data.times[i] for i in range(1, len(data.times))
                    if data.gripper_targets[i] != data.gripper_targets[i-1]]
    anchors = sorted(set(anchors))
    # 端点・切替の近くの格子点を除き、既存形式の最小間隔を守る。
    grid = []
    for k in range(1, math.ceil(duration / dt)):
        t = k * dt
        i = bisect_left(anchors, t)
        if any(abs(t-a) < .001 + 1e-12 for a in anchors[max(0, i-1):i+1]):
            continue
        if not grid or t-grid[-1] >= .001:
            grid.append(t)
    times = tuple(sorted(anchors + grid))
    velocities = data.velocities()
    positions, gripper_positions, gripper_targets = [], [], []
    for t in times:
        i = min(bisect_right(data.times, t)-1, len(data.times)-2)
        h = data.times[i+1]-data.times[i]
        u = (t-data.times[i])/h
        positions.append(tuple(
            (2*u**3-3*u**2+1)*q0 + (u**3-2*u**2+u)*h*v0
            + (-2*u**3+3*u**2)*q1 + (u**3-u**2)*h*v1
            for q0, q1, v0, v1 in zip(data.positions[i], data.positions[i+1],
                                      velocities[i], velocities[i+1])))
        if data.gripper_targets:
            gripper_positions.append((1-u)*data.gripper_positions[i]+u*data.gripper_positions[i+1])
            gripper_targets.append(data.gripper_targets[bisect_right(data.times, t)-1])
    # 浮動小数点演算にかかわらず端点を完全に保持。
    positions[0], positions[-1] = data.positions[0], data.positions[-1]
    result = Trajectory(times, tuple(positions),
                        gripper_positions=tuple(gripper_positions),
                        gripper_targets=tuple(gripper_targets))
    result.check_shape()
    return result


def save_trajectory(data, path, metadata=None, *, overwrite=False):
    """既定は上書き禁止。書込み前にJSONを構築・検査する。"""
    raw = data.to_dict()
    raw['metadata'] = dict(metadata or {})
    encoded = json.dumps(raw, indent=2, allow_nan=False)
    with Path(path).open('w' if overwrite else 'x') as stream:
        stream.write(encoded)


def resample_file(source_path, output_path, dt=0.02, *, overwrite=False):
    """元ファイルを変更せず、由来と処理条件を付けたJSONを保存。"""
    content = Path(source_path).read_bytes()
    raw = json.loads(content)
    result = resample_trajectory(Trajectory.from_dict(raw), dt)
    metadata = dict(raw.get('metadata') or {})
    metadata['processing'] = dict(method='monotone_cubic_hermite', resample_dt=dt,
                                  smoothing=None, source_file=str(source_path),
                                  source_sha256=hashlib.sha256(content).hexdigest())
    save_trajectory(result, output_path, metadata, overwrite=overwrite)
    return result


def save_trajectory_pair(data, raw_path, processed_path, resample_dt=0.02, metadata=None):
    """生データを先に保存。後処理が失敗しても生データを残す。"""
    if Path(processed_path).exists() or Path(raw_path).resolve() == Path(processed_path).resolve():
        raise ValueError('処理済み保存先には新しい別ファイル名を指定してください')
    save_trajectory(data, raw_path, metadata)
    return resample_file(raw_path, processed_path, resample_dt)
