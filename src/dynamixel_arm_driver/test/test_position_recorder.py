"""CSVの対応付け、終了時の排出、記録障害の分離を検証する。"""

import csv
import json
import threading
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from rclpy.parameter import Parameter

from dynamixel_arm_driver.motor_io_node import MotorIoNode
from dynamixel_arm_driver.position_recorder import PositionRecorder, default_position_csv_directory


def test_default_directory_is_repository_root_regardless_of_cwd(tmp_path, monkeypatch):
    expected = Path(__file__).resolve().parents[3] / 'arm_move_logs'
    monkeypatch.chdir(tmp_path)
    assert Path(default_position_csv_directory()) == expected


def test_local_datetime_filename_and_collision_preserve_existing_files(tmp_path):
    fixed = datetime(2026, 10, 20, 12, 34, 56, tzinfo=timezone.utc).astimezone()
    with patch('dynamixel_arm_driver.position_recorder.datetime') as clock:
        clock.now.return_value = fixed
        first = PositionRecorder(str(tmp_path), {})
        first.close()
        original = first.path.read_bytes()
        second = PositionRecorder(str(tmp_path), {})
        second.close()
    assert first.path.name == fixed.strftime('%Y-%m-%d-%H-%M-%S.csv')
    assert first.metadata_path.stem == first.path.stem
    assert second.path.stem == first.path.stem + '_1'
    assert first.path.read_bytes() == original


def test_csv_preserves_events_and_drains_on_close(tmp_path):
    recorder = PositionRecorder(str(tmp_path), {'transport': 'FAKE'})
    start = recorder.started_ns
    recorder.record('tx', {1: 2048, 2: -100}, start + 1, start + 10, 5, 5)
    recorder.record('rx', {1: 2040, 2: -110}, start + 11, start + 20, 6, 5)
    recorder.close()
    recorder.close()
    with recorder.path.open() as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 4
    assert [row['event'] for row in rows] == ['tx', 'tx', 'rx', 'rx']
    assert {row['command_sequence'] for row in rows} == {'5'}
    assert rows[3]['position_raw'] == '-110'
    assert rows[2]['io_start_ns'] == '11'
    assert rows[2]['io_end_ns'] == rows[2]['elapsed_ns'] == '20'
    metadata = json.loads(recorder.metadata_path.read_text())
    assert metadata['complete'] and metadata['transport'] == 'FAKE'
    assert metadata['start_utc_ns'] > 0
    other = PositionRecorder(str(tmp_path), {})
    other.close()
    assert other.path != recorder.path


def test_write_failure_does_not_escape_to_control(tmp_path):
    recorder = PositionRecorder(str(tmp_path), {})
    recorder._writer = Mock()
    recorder._writer.writerows.side_effect = OSError('disk full')
    recorder.record('rx', {1: 5}, 1, 2, 1, None)
    recorder.close()
    assert 'disk full' in recorder.error
    assert not json.loads(recorder.metadata_path.read_text())['complete']
    recorder.record('rx', {1: 6}, 3, 4, 2, None)


def test_queue_overflow_is_reported_and_pending_events_saved(tmp_path):
    recorder = PositionRecorder(str(tmp_path), {}, queue_size=1)
    entered, release = threading.Event(), threading.Event()
    writer = recorder._writer

    def blocked_write(rows):
        entered.set()
        assert release.wait(2)
        writer.writerows(rows)

    recorder._writer = SimpleNamespace(writerows=blocked_write)
    recorder.record('rx', {1: 1}, 1, 2, 1, None)
    try:
        assert entered.wait(2)
        recorder.record('rx', {1: 2}, 3, 4, 2, None)
        recorder.record('rx', {1: 3}, 5, 6, 3, None)
        assert 'event 3' in recorder.error
    finally:
        release.set()
        recorder.close()
    with recorder.path.open() as stream:
        assert len(list(csv.DictReader(stream))) == 2


def make_node(tmp_path):
    settings = {'record_positions': False, 'plot_positions': False, 'position_csv_directory': str(tmp_path),
                'config_file': 'test.yaml', 'use_fake_transport': True}
    node = SimpleNamespace(
        _recorder=None, _plot_recorders=[], _lock=threading.RLock(),
        config=SimpleNamespace(joints=[SimpleNamespace(motor_id=1, name='joint_1',
                               zero_position_raw=2048, direction=-1, gear_ratio=2.0)]),
        get_parameter=lambda name: SimpleNamespace(value=settings[name]),
        get_fully_qualified_name=lambda: '/follower/motor_io', get_logger=lambda: Mock(),
    )
    for name in ('_start_position_recording', '_stop_position_recording',
                 '_set_recording_parameters', '_record_position_event', '_check_recording',
                 '_finish_position_plots'):
        setattr(node, name, getattr(MotorIoNode, name).__get__(node))

    def set_parameters(parameters):
        result = node._set_recording_parameters(parameters)
        if result.successful:
            settings.update({parameter.name: parameter.value for parameter in parameters})
        return [result]

    node.set_parameters = set_parameters
    return node, settings


def test_parameter_toggle_directory_validation_and_error_stop(tmp_path):
    node, settings = make_node(tmp_path)
    assert node.set_parameters([Parameter('record_positions', value=True)])[0].successful
    first = node._recorder
    assert not node.set_parameters([
        Parameter('position_csv_directory', value=str(tmp_path / 'other'))])[0].successful
    node._record_position_event('rx', {1: 100}, first.started_ns, first.started_ns + 1, 1, None)
    assert node.set_parameters([Parameter('record_positions', value=False)])[0].successful
    assert node._recorder is None and first._csv_closed.is_set()
    node._finish_position_plots(wait=True)
    assert node.set_parameters([Parameter('record_positions', value=True)])[0].successful
    second = node._recorder
    assert second.path != first.path
    second.error = 'test error'
    node._check_recording()
    assert not settings['record_positions'] and node._recorder is None
    invalid = tmp_path / 'file'
    invalid.write_text('not a directory')
    node.set_parameters([Parameter('position_csv_directory', value=str(invalid))])
    assert not node.set_parameters([Parameter('record_positions', value=True)])[0].successful
    assert not settings['record_positions'] and node._recorder is None


def test_plot_worker_does_not_block_csv_stop_and_shutdown_waits(tmp_path):
    node, settings = make_node(tmp_path)
    entered, release = threading.Event(), threading.Event()

    def blocked_plot(csv_path, metadata_path):
        entered.set()
        assert release.wait(3)
        return csv_path.with_suffix('.png')

    with patch('dynamixel_arm_driver.position_plot.save_position_plot', side_effect=blocked_plot):
        assert node.set_parameters([Parameter('plot_positions', value=True),
                                    Parameter('record_positions', value=True)])[0].successful
        recorder = node._recorder
        calibration = recorder.metadata['position_calibration']['1']
        assert calibration['zero_position_raw'] == 2048
        assert calibration['degrees_per_tick'] == -360 / (4096 * 2)
        try:
            assert node.set_parameters([Parameter('record_positions', value=False)])[0].successful
            assert entered.wait(2)
            assert not settings['record_positions'] and not recorder.finished
            assert recorder.path.exists() and recorder._csv_closed.is_set()
        finally:
            release.set()
            node._finish_position_plots(wait=True)
        assert recorder.finished and not node._plot_recorders


def test_plot_failure_keeps_successful_csv(tmp_path):
    with patch('dynamixel_arm_driver.position_plot.save_position_plot', side_effect=OSError('PNG failure')):
        recorder = PositionRecorder(str(tmp_path), {}, plot_positions=True)
        recorder.record('rx', {1: 123}, recorder.started_ns, recorder.started_ns + 10, 1, None)
        recorder.close()
    assert recorder.error == '' and recorder.plot_error == 'PNG failure'
    metadata = json.loads(recorder.metadata_path.read_text())
    assert metadata['complete'] and metadata['plot_status'] == 'failed'
    with recorder.path.open() as stream:
        assert len(list(csv.DictReader(stream))) == 1
