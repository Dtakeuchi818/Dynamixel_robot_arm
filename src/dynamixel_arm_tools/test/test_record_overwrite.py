"""記録前の上書き承認と、拒否したときの既存ファイル保持。"""
from argparse import Namespace
from unittest.mock import patch

import pytest

from dynamixel_arm_core.trajectory_processing import save_trajectory, resample_file
from dynamixel_arm_core.trajectory import Trajectory
from dynamixel_arm_tools.teach_repeat import confirm_record_overwrites, record, read


@pytest.mark.parametrize('answer', ['y', 'yes', 'OK', ' Y '])
def test_accept_existing_paths(tmp_path, answer, capsys):
    raw, processed = tmp_path/'raw.json', tmp_path/'raw_interpolated.json'
    raw.write_text('old raw')
    processed.write_text('old processed')
    with patch('builtins.input', return_value=answer):
        approved = confirm_record_overwrites([raw, processed])
    assert approved == {raw, processed}
    shown = capsys.readouterr().out
    assert str(raw) in shown and str(processed) in shown
    assert raw.read_text() == 'old raw'
    data = Trajectory((0., 1.), ((0.,)*6, (.1,)*6))
    save_trajectory(data, raw, overwrite=raw in approved)
    resample_file(raw, processed, overwrite=processed in approved)
    assert read(raw) == data
    assert read(processed).positions[-1] == data.positions[-1]


@pytest.mark.parametrize('answer', ['', 'n', 'no', 'unexpected', EOFError, KeyboardInterrupt])
def test_decline_before_ros_start(tmp_path, answer):
    raw, processed = tmp_path/'raw.json', tmp_path/'raw_interpolated.json'
    raw.write_text('old raw')
    processed.write_text('old processed')
    options = {'side_effect': answer} if isinstance(answer, type) else {'return_value': answer}
    with patch('builtins.input', **options):
        record(Namespace(file=str(raw), interpolate=True))
    assert raw.read_text() == 'old raw'
    assert processed.read_text() == 'old processed'


def test_new_paths_need_no_confirmation(tmp_path):
    with patch('builtins.input', side_effect=AssertionError('unexpected prompt')):
        assert confirm_record_overwrites([tmp_path/'new.json']) == set()
