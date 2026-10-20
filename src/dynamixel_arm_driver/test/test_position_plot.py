"""校正変換と、GUIを使わない6軸位置画像を確認する。"""

import csv
import json

import pytest
from matplotlib.figure import Figure

from dynamixel_arm_driver.position_plot import load_position_series, save_position_plot


def test_six_axes_calibration_lines_and_png(tmp_path, monkeypatch):
    csv_path = tmp_path / '2026-10-20-12-34-56.csv'
    metadata_path = csv_path.with_suffix('.json')
    metadata = {
        'joints': {str(i): f'joint_{i}' for i in range(1, 7)},
        'position_calibration': {
            str(i): {'zero_position_raw': 2048, 'degrees_per_tick': -360 / (4096 * 2)}
            for i in range(1, 7)},
        'transport': 'FAKE',
    }
    metadata_path.write_text(json.dumps(metadata))
    with csv_path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=['motor_id', 'event', 'io_end_ns', 'position_raw'])
        writer.writeheader()
        writer.writerows([
            dict(motor_id=1, event='tx', io_end_ns=1000000000, position_raw=0),
            dict(motor_id=1, event='tx', io_end_ns=2000000000, position_raw=2048),
            dict(motor_id=1, event='rx', io_end_ns=2500000000, position_raw=1024),
            dict(motor_id=2, event='rx', io_end_ns=3000000000, position_raw=2048),
        ])
    series, end = load_position_series(csv_path, metadata)
    assert end == 3
    assert series['1']['tx'] == [(1, 90), (2, 0)]
    assert series['1']['rx'] == [(2.5, 45)]
    assert not series['2']['tx'] and not series['3']['rx']
    original_save = Figure.savefig

    def check_and_save(figure, *args, **kwargs):
        assert len(figure.axes) == 6
        command, measured = figure.axes[0].lines
        assert command.get_drawstyle() == 'steps-post'
        assert list(command.get_xdata()) == [1, 2, 3]
        assert list(command.get_ydata()) == [90, 0, 0]
        assert measured.get_drawstyle() == 'default'
        assert measured.get_ydata()[0] == pytest.approx(45)
        assert len(figure.axes[1].lines) == 1  # 読取専用の軸
        assert figure.axes[2].texts[0].get_text() == 'No data'
        assert figure.axes[0].get_ylabel() == 'Angle [deg]'
        original_save(figure, *args, **kwargs)

    monkeypatch.setattr(Figure, 'savefig', check_and_save)
    png = save_position_plot(csv_path, metadata_path)
    assert png == csv_path.with_suffix('.png')
    assert png.read_bytes().startswith(b'\x89PNG\r\n\x1a\n')
    assert png.stat().st_size > 10000
