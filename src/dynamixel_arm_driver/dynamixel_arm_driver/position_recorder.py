"""位置の通信イベントを制御スレッドから分離してCSVへ記録する。"""

import csv
import json
from datetime import datetime
from pathlib import Path
from queue import Empty, Full, Queue
from threading import Event, Lock, Thread
from time import monotonic_ns, time_ns


def default_position_csv_directory() -> str:
    """起動ディレクトリによらず、ソースを含むリポジトリの保存先を返す。"""
    for parent in Path(__file__).resolve().parents:
        if (parent / 'src/dynamixel_arm_driver/package.xml').is_file():
            return str(parent / 'arm_move_logs')
    raise RuntimeError('リポジトリルートを特定できません')


class PositionRecorder:
    def __init__(self, directory: str, metadata: dict, *, queue_size: int = 10000,
                 plot_positions: bool = False):
        if not directory.strip():
            raise ValueError('CSV directory must not be empty')
        directory = Path(directory).expanduser()
        directory.mkdir(parents=True, exist_ok=True)
        stem = datetime.now().astimezone().strftime('%Y-%m-%d-%H-%M-%S')
        # 同秒の再開や別ノードとの衝突時だけ連番を付け、既存CSVを上書きしない。
        suffix = 0
        while True:
            name = stem if suffix == 0 else f'{stem}_{suffix}'
            self.path = directory / (name + '.csv')
            self.metadata_path = directory / (name + '.json')
            if self.metadata_path.exists():
                suffix += 1
                continue
            try:
                self._file = self.path.open('x', newline='', encoding='utf-8')
                break
            except FileExistsError:
                suffix += 1
        self.started_ns = monotonic_ns()
        self.metadata = dict(metadata, start_monotonic_ns=self.started_ns,
                             start_utc_ns=time_ns(), clock='monotonic_ns',
                             complete=False, error='',
                             filename_timezone=str(datetime.now().astimezone().tzinfo),
                             timestamp_semantics='PC SDK call boundaries; not motor sampling time',
                             sequence_scope='bus lifetime; command_sequence may precede recording')
        self.error = ''
        self.plot_error = ''
        self.plot_path = None
        self._plot_positions = plot_positions
        self.metadata['plot_status'] = 'pending' if plot_positions else 'disabled'
        self._csv_closed = Event()
        self._queue = Queue(maxsize=queue_size)
        self._stop = Event()
        self._lock = Lock()
        self._closed = False
        try:
            self._writer = csv.writer(self._file)
            self._writer.writerow(['elapsed_ns', 'event', 'sequence', 'command_sequence',
                                   'motor_id', 'position_raw', 'io_start_ns', 'io_end_ns',
                                   'tool0_command_x_m', 'tool0_command_y_m', 'tool0_command_z_m',
                                   'tool0_measured_x_m', 'tool0_measured_y_m', 'tool0_measured_z_m'])
            self._file.flush()
            self._write_metadata()
        except Exception:
            self._file.close()
            raise
        self._thread = Thread(target=self._run, name='position-csv-writer', daemon=True)
        self._thread.start()

    def _write_metadata(self):
        self.metadata_path.write_text(json.dumps(self.metadata, ensure_ascii=False, indent=2) + '\n',
                                      encoding='utf-8')

    def record(self, event, values, started, finished, sequence, command_sequence,
               command_tool0=None, measured_tool0=None):
        with self._lock:
            if self._closed or self.error:
                return
            command_tool0 = command_tool0 or (None, None, None)
            measured_tool0 = measured_tool0 or (None, None, None)
            rows = [(finished - self.started_ns, event, sequence, command_sequence,
                     motor_id, raw, started - self.started_ns, finished - self.started_ns,
                     *command_tool0, *measured_tool0)
                    for motor_id, raw in values.items()]
            try:
                self._queue.put_nowait(rows)
            except Full:
                self.error = f'CSV queue full: event {sequence} was not recorded'
                self._stop.set()

    def fail(self, message: str) -> None:
        """記録付帯処理の異常を通知し、制御処理へ例外を伝播させず停止する。"""

        with self._lock:
            if not self.error:
                self.error = message
            self._stop.set()

    def _run(self):
        try:
            while not self._stop.is_set() or not self._queue.empty():
                try:
                    rows = self._queue.get(timeout=0.1)
                except Empty:
                    self._file.flush()
                    continue
                self._writer.writerows(rows)
                self._file.flush()
        except Exception as exc:
            with self._lock:
                self.error = f'CSV write failed: {exc}'
                self._stop.set()
        finally:
            try:
                self._file.close()
            except Exception as exc:
                self.error = self.error or f'CSV close failed: {exc}'
            self.metadata.update(stop_utc_ns=time_ns(), error=self.error,
                                 complete=not bool(self.error))
            try:
                self._write_metadata()
            except Exception as exc:
                self.error = self.error or f'CSV metadata write failed: {exc}'
            self._csv_closed.set()
        if self._plot_positions:
            try:
                from .position_plot import save_position_plot
                self.plot_path = save_position_plot(self.path, self.metadata_path)
                self.metadata.update(plot_status='saved', plot_path=str(self.plot_path))
            except Exception as exc:
                self.plot_error = str(exc)
                self.metadata.update(plot_status='failed', plot_error=self.plot_error)
            try:
                self._write_metadata()
            except Exception as exc:
                self.plot_error = self.plot_error or f'Plot metadata write failed: {exc}'

    def close(self, *, wait_for_plot: bool = True):
        with self._lock:
            self._closed = True
            self._stop.set()
        self._csv_closed.wait()
        if wait_for_plot:
            self._thread.join()

    @property
    def finished(self) -> bool:
        return not self._thread.is_alive()
