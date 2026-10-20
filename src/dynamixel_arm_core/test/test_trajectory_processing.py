"""保存データの由来、端点、補間形状と離散イベントを検証する。"""
import hashlib
import json

import pytest

from dynamixel_arm_core.trajectory import Trajectory
from dynamixel_arm_core.trajectory_processing import (
    trajectory_from_actions, resample_trajectory, resample_file, save_trajectory_pair,
)


def test_hermite_shape_and_endpoints():
    raw = trajectory_from_actions([[0.]*6, [1.]*6], times=[0., 1.])
    result = resample_trajectory(raw, .25)
    assert result.positions[1] == pytest.approx((.15625,)*6)
    assert result.positions[0] == raw.positions[0]
    assert result.positions[-1] == raw.positions[-1]
    assert all(0 <= q <= 1 for row in result.positions for q in row)


def test_tail_and_gripper_event():
    raw = Trajectory((0., .0395, .1005), ((0.,)*6, (.1,)*6, (.2,)*6),
                     gripper_positions=(0., .3, .5), gripper_targets=(0, 1, 1))
    result = resample_trajectory(raw, .02)
    assert result.times[-1] == .1005
    assert .0395 in result.times
    assert all(b-a >= .001 for a, b in zip(result.times, result.times[1:]))
    assert all(g == int(t >= .0395) for t, g in zip(result.times, result.gripper_targets))
    assert Trajectory.from_dict(result.to_dict()) == result


def test_pair_provenance_and_no_overwrite(tmp_path):
    raw_path, output = tmp_path/'raw.json', tmp_path/'processed.json'
    data = trajectory_from_actions([[0.]*6, [.1]*6], 1.)
    save_trajectory_pair(data, raw_path, output, metadata={'source': 'lerobot', 'chunk_id': 3})
    original = raw_path.read_bytes()
    saved = json.loads(output.read_text())
    assert saved['metadata']['source'] == 'lerobot'
    assert saved['metadata']['processing']['source_sha256'] == hashlib.sha256(original).hexdigest()
    with pytest.raises(FileExistsError):
        resample_file(raw_path, output)
    assert raw_path.read_bytes() == original
    with pytest.raises(ValueError):
        save_trajectory_pair(data, tmp_path/'other.json', output)
    assert not (tmp_path/'other.json').exists()


def test_failed_processing_keeps_raw(tmp_path):
    raw_path = tmp_path/'raw.json'
    data = trajectory_from_actions([[0.]*6, [.1]*6], 1.)
    with pytest.raises(ValueError):
        save_trajectory_pair(data, raw_path, tmp_path/'out.json', resample_dt=0.)
    assert Trajectory.from_dict(json.loads(raw_path.read_text())) == data


@pytest.mark.parametrize('dt', [0., -.1, .0009, float('nan'), float('inf')])
def test_invalid_period(dt):
    with pytest.raises(ValueError):
        resample_trajectory(trajectory_from_actions([[0.]*6, [1.]*6]), dt)


def test_irregular_times_and_invalid_actions():
    assert trajectory_from_actions([[0.]*6]*3, times=[0., .2, .7]).times == (0., .2, .7)
    for rows in ([], [[0.]*6], [[0.]*5]*2, [[float('nan')]*6]*2):
        with pytest.raises(ValueError):
            trajectory_from_actions(rows)
