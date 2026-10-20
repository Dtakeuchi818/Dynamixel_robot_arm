"""保存済みCSVと記録時の校正情報から位置比較画像を生成する。"""

import csv
import json
from pathlib import Path
from threading import Lock


_plot_lock = Lock()  # Matplotlibを複数の記録終了スレッドから同時に操作しない。


def load_position_series(csv_path: Path, metadata: dict) -> tuple[dict, float]:
    calibration = metadata['position_calibration']
    series = {motor_id: {'tx': [], 'rx': []} for motor_id in calibration}
    end_time = 0.0
    with csv_path.open(newline='', encoding='utf-8') as stream:
        for row in csv.DictReader(stream):
            motor_id, event = row['motor_id'], row['event']
            if motor_id not in series or event not in ('tx', 'rx'):
                continue
            time_sec = int(row['io_end_ns']) / 1e9
            config = calibration[motor_id]
            degrees = (int(row['position_raw']) - config['zero_position_raw']) * config['degrees_per_tick']
            series[motor_id][event].append((time_sec, degrees))
            end_time = max(end_time, time_sec)
    for events in series.values():
        for points in events.values():
            points.sort(key=lambda point: point[0])
    return series, end_time


def save_position_plot(csv_path: Path, metadata_path: Path) -> Path:
    metadata = json.loads(metadata_path.read_text(encoding='utf-8'))
    series, end_time = load_position_series(csv_path, metadata)
    output = csv_path.with_suffix('.png')
    with _plot_lock:
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from matplotlib.figure import Figure

        count = max(6, len(series))
        figure = Figure(figsize=(12, 3 * ((count + 1) // 2)), layout='constrained')
        FigureCanvasAgg(figure)
        axes = figure.subplots((count + 1) // 2, 2, sharex=True).flat
        title = f"Position commands and measurements | {csv_path.stem} | {metadata.get('transport', '')}"
        if metadata.get('error'):
            title += ' | INCOMPLETE RECORDING'
        figure.suptitle(title)
        for index, axis in enumerate(axes):
            if index >= len(series):
                axis.set_title(f'Axis {index + 1}')
                axis.text(0.5, 0.5, 'No data', ha='center', va='center', transform=axis.transAxes)
            else:
                motor_id = list(series)[index]
                axis.set_title(f"{metadata['joints'][motor_id]} (ID {motor_id})")
                events = series[motor_id]
                if events['tx']:
                    points = list(events['tx'])
                    if points[-1][0] < end_time:
                        points.append((end_time, points[-1][1]))
                    axis.step(*zip(*points), where='post', color='tab:orange',
                              label='Command', marker='.', markersize=2, linewidth=1.2)
                if events['rx']:
                    axis.plot(*zip(*events['rx']), color='tab:blue', label='Measured',
                              marker='.', markersize=2, linewidth=1.0)
                if events['tx'] or events['rx']:
                    axis.legend(loc='best')
                else:
                    axis.text(0.5, 0.5, 'No data', ha='center', va='center', transform=axis.transAxes)
            axis.set_xlabel('Elapsed time [s]')
            axis.set_ylabel('Angle [deg]')
            axis.grid(True, alpha=0.3)
            axis.set_xlim(0, end_time if end_time > 0 else 1)
        try:
            figure.savefig(output, dpi=160)
        finally:
            figure.clear()
    return output
