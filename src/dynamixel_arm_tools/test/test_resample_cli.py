"""ROSを起動しない後処理CLIとLeRobot保存例を検証。"""
import json
from pathlib import Path
import subprocess
import sys


def test_save_lerobot_then_resample(tmp_path):
    root = Path(__file__).resolve().parents[3]
    actions, raw, processed = (tmp_path/name for name in ('actions.json', 'raw.json', 'processed.json'))
    actions.write_text(json.dumps([[0.]*6, [.1]*6, [0.]*6]))
    command = [sys.executable, str(root/'examples/lerobot_trajectory.py'),
               '--actions-json', str(actions), '--raw-file', str(raw),
               '--processed-file', str(processed), '--sample-period', '1.']
    subprocess.run(command, check=True, capture_output=True, text=True)
    assert len(json.loads(raw.read_text())['points']) == 3
    assert len(json.loads(processed.read_text())['points']) == 101
    output = tmp_path/'second.json'
    cli = [sys.executable, '-m', 'dynamixel_arm_tools.teach_repeat', 'resample',
           str(raw), str(output), '--resample-dt', '.1']
    subprocess.run(cli, check=True, capture_output=True, text=True)
    original = output.read_bytes()
    rejected = subprocess.run(cli, capture_output=True, text=True)
    assert rejected.returncode != 0
    assert output.read_bytes() == original
