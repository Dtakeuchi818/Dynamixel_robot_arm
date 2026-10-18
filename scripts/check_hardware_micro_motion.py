"""Bounded, direct motor test. Requires --execute; leaves all tested motors torque OFF."""

import argparse
import json
import math
import os
from pathlib import Path
import time

from dynamixel_arm_core.configuration import load_arm_config
from dynamixel_arm_core.joint_converter import JointConverter
from dynamixel_arm_core.transport import DynamixelSdkTransport


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default='runtime_configs/follower.yaml')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--verify-hold-only', action='store_true', help='Write/read current goals with torque OFF; never enable torque')
    args = parser.parse_args()
    config = load_arm_config(args.config)
    assert not config.read_only
    port_path = os.path.realpath(config.bus.port)
    for process in Path('/proc').iterdir():
        if not process.name.isdigit() or process.name == str(os.getpid()):
            continue
        try:
            descriptors = list((process / 'fd').iterdir())
        except OSError:
            continue
        for fd in descriptors:
            try:
                in_use = os.path.realpath(fd) == port_path
            except OSError:
                continue
            if in_use:
                raise RuntimeError(f'Port already used by PID {process.name}')
    transport = DynamixelSdkTransport(config.bus.port, config.bus.baudrate, config.bus.protocol_version)
    joints = list(config.joints)
    ids = [joint.motor_id for joint in joints]
    selected = next(j for j in joints if j.name == 'joint_2')
    selected_id = selected.motor_id
    changed = False
    saved = {}
    report = {'phases': []}

    def read(motor_id, address, length, signed=False):
        return int.from_bytes(transport.read(motor_id, address, length), 'little', signed=signed)

    def write(motor_id, address, length, value):
        transport.write(motor_id, address, int(value).to_bytes(length, 'little', signed=value < 0))

    def positions():
        return {motor_id: int.from_bytes(value, 'little', signed=True)
                for motor_id, value in transport.sync_read(ids, 132, 4).items()}

    transport.open()
    try:
        for joint in joints:
            motor_id = joint.motor_id
            model = read(motor_id, 0, 2)
            assert model in (1020, 1030, 1100, 1110, 1120, 1130), (motor_id, model)
            assert read(motor_id, 64, 1) == 0, f'ID {motor_id}: torque must initially be OFF'
            assert read(motor_id, 11, 1) == 3 and read(motor_id, 10, 1) == 0
            assert read(motor_id, 70, 1) == 0
            assert read(motor_id, 20, 4, True) == 0
            saved[motor_id] = {address: read(motor_id, address, length)
                               for address, length in ((98, 1), (108, 4), (112, 4))}
        initial = positions()
        stable_samples = 0
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            time.sleep(0.3)
            baseline = positions()
            drift = {i: baseline[i] - initial[i] for i in ids}
            stable_samples = stable_samples + 1 if all(abs(drift[i]) <= 2 for i in ids) else 0
            if stable_samples >= 3:
                break
            initial = baseline
        assert stable_samples >= 3, f'Arm is not stationary; no torque enabled. Last drift counts: {drift}'
        for joint in joints:
            raw = baseline[joint.motor_id]
            q = JointConverter(joint).position_raw_to_rad(raw)
            assert joint.lower_limit <= q <= joint.upper_limit, (joint.name, q)
            assert read(joint.motor_id, 52, 4) <= raw <= read(joint.motor_id, 48, 4)
        step = math.floor(0.01 * 4096 / (2 * math.pi) * selected.gear_ratio)
        assert step > 0
        targets = [baseline[selected_id] + step, baseline[selected_id], baseline[selected_id] - step, baseline[selected_id]]
        converter = JointConverter(selected)
        assert all(selected.lower_limit <= converter.position_raw_to_rad(raw) <= selected.upper_limit for raw in targets)
        print('PLAN', json.dumps({'baseline_raw': baseline, 'joint_2_targets_raw': targets, 'step_rad': step * 2 * math.pi / 4096 / selected.gear_ratio}), flush=True)
        if not args.execute:
            return
        changed = True
        for motor_id in ids:
            write(motor_id, 98, 1, 0)
            assert read(motor_id, 98, 1) == 0
            write(motor_id, 116, 4, baseline[motor_id])
            actual_goal = read(motor_id, 116, 4)
            print(f'HOLD_READBACK ID={motor_id} requested={baseline[motor_id]} actual={actual_goal}', flush=True)
            assert abs(actual_goal - baseline[motor_id]) <= 2, f'ID {motor_id}: requested goal {baseline[motor_id]}, readback {actual_goal}'
        if args.verify_hold_only:
            return
        write(selected_id, 108, 4, 1)
        write(selected_id, 112, 4, 1)
        for motor_id in ids:
            write(motor_id, 64, 1, 1)
            assert read(motor_id, 64, 1) == 1
            write(motor_id, 98, 1, 25)

        def observe(label, target, duration):
            write(selected_id, 116, 4, target)
            assert read(selected_id, 116, 4) == target
            maximum = {i: 0 for i in ids}
            minimum = {i: 0 for i in ids}
            end = time.monotonic() + duration
            while time.monotonic() < end:
                actual = positions()
                delta = {i: actual[i] - baseline[i] for i in ids}
                for i in ids:
                    maximum[i] = max(maximum[i], delta[i])
                    minimum[i] = min(minimum[i], delta[i])
                assert all(abs(delta[i]) <= step for i in ids), f'Motion guard: {delta}'
                assert all(read(i, 70, 1) == 0 and read(i, 64, 1) == 1 for i in ids)
                time.sleep(0.02)
            result = {'phase': label, 'goal_raw': target, 'actual_raw': actual,
                      'delta_counts': delta, 'min_delta': minimum, 'max_delta': maximum,
                      'joint_2_current_raw': read(selected_id, 126, 2, True)}
            report['phases'].append(result)
            print(json.dumps(result), flush=True)

        observe('hold', baseline[selected_id], 0.5)
        for label, target in zip(('plus', 'return', 'minus', 'return'), targets):
            observe(label, target, 1.2)
    except BaseException as exc:
        report['error'] = str(exc)
        print('ABORT', repr(exc), flush=True)
        raise
    finally:
        try:
            if changed:
                errors = []
                for motor_id in ids:
                    try:
                        write(motor_id, 64, 1, 0)
                        assert read(motor_id, 64, 1) == 0
                    except BaseException as exc:
                        errors.append(f'ID {motor_id}: {exc}')
                print('TORQUE_OFF', 'verified on all motors' if not errors else errors, flush=True)
                if not errors:
                    for motor_id in ids:
                        write(motor_id, 98, 1, 0)
                        for address, length in ((108, 4), (112, 4), (98, 1)):
                            value = saved[motor_id][address]
                            write(motor_id, address, length, 0 if address == 98 and value == 255 else value)
        finally:
            transport.close()
            Path('/tmp/hardware_micro_motion_result.json').write_text(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
