"""Joint-space PTP planning and execution through the leased arm API."""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
from datetime import datetime
import json
import math
from pathlib import Path
from time import monotonic, sleep
from uuid import uuid4

import yaml

from dynamixel_arm_core import load_arm_config


@dataclass(frozen=True)
class Settings:
    rate_hz: float = 50.0
    speed_rad_s: float = 0.03
    min_duration_sec: float = 1.0
    position_tolerance_rad: float = 0.0031
    settle_time_sec: float = 0.5
    settle_velocity_rad_s: float = 0.03
    timeout_sec: float = 8.0
    state_timeout_sec: float = 0.3
    hold_tolerance_rad: float = 0.0062
    tracking_tolerance_rad: float = 0.03
    max_start_displacement_rad: float = 0.01


def load_program(path):
    with Path(path).open(encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict) or set(data) - {"settings", "points"}:
        raise ValueError("PTP YAMLにはsettingsとpointsを指定してください")
    settings = Settings(**data.get("settings", {}))
    if any(not math.isfinite(value) or value <= 0 for value in asdict(settings).values()):
        raise ValueError("settingsはすべて正の有限値にしてください")
    if settings.rate_hz > 50.0:
        raise ValueError("rate_hzはドライバ周期に合わせ50以下にしてください")
    if not isinstance(data.get("points"), list) or not data["points"]:
        raise ValueError("pointsには1点以上が必要です")
    return settings, data["points"]


def validate_pose(position, config):
    for joint in config.joints:
        q = position.get(joint.name)
        if q is None or not math.isfinite(q) or not joint.lower_limit <= q <= joint.upper_limit:
            raise ValueError(f"{joint.name}: 角度欠落・非有限値・可動域外: {q}")


def build_plan(config, settings, points, start):
    """Resolve all targets before acquiring control. Unspecified joints hold start."""
    validate_pose(start, config)
    previous = dict(start)
    result = []
    for index, point in enumerate(points):
        if not isinstance(point, dict) or set(point) - {"name", "offset_deg", "positions_deg", "duration_sec"}:
            raise ValueError(f"point {index}: 未定義の設定です")
        keys = [key for key in ("offset_deg", "positions_deg") if key in point]
        if len(keys) != 1 or not isinstance(point[keys[0]], dict):
            raise ValueError(f"point {index}: offset_degまたはpositions_degを一つ指定してください")
        key = keys[0]
        if set(point[key]) - set(config.joint_names):
            raise ValueError(f"point {index}: 未定義の関節名です")
        target = dict(start)
        for name, degrees in point[key].items():
            if isinstance(degrees, bool):
                raise ValueError("角度にboolは指定できません")
            target[name] = math.radians(float(degrees)) + (start[name] if key == "offset_deg" else 0.0)
        validate_pose(target, config)
        if any(abs(target[name] - start[name]) > settings.max_start_displacement_rad for name in start):
            raise ValueError(f"point {index}: max_start_displacement_radを超えています")
        # Quintic smoothstep has peak derivative 1.875. Limit per-cycle movement too.
        required = max(
            1.875 * abs(target[j.name] - previous[j.name]) /
            min(settings.speed_rad_s, j.velocity_limit, j.max_command_step * settings.rate_hz)
            for j in config.joints
        )
        duration = max(settings.min_duration_sec, required)
        if "duration_sec" in point:
            requested = float(point["duration_sec"])
            if not math.isfinite(requested) or requested < duration:
                raise ValueError(f"point {index}: duration_secは{duration:.3f}秒以上が必要です")
            duration = requested
        result.append({"name": str(point.get("name", f"point_{index + 1}")),
                       "target": target, "duration_sec": duration})
        previous = target
    return result


def interpolate(start, target, fraction):
    u = min(max(fraction, 0.0), 1.0)
    blend = u ** 3 * (10.0 - 15.0 * u + 6.0 * u ** 2)
    return {name: start[name] + blend * (target[name] - start[name]) for name in start}


def execute_plan(arm, config, settings, plan, start, report, owner, now=monotonic, wait=sleep):
    """Stream bounded setpoints and wait for measured settling at every point."""
    acquired = False
    try:
        arm.acquire_control(timeout_sec=1.0)
        acquired = True
        deadline = now() + 3.0
        while True:
            status = arm.status()
            if status.faulted:
                raise RuntimeError(status.message)
            if status.mode == "LEROBOT" and status.control_owner == owner and status.ready:
                break
            if now() >= deadline:
                raise TimeoutError("制御権の反映を確認できませんでした")
            wait(0.02)
        previous = dict(start)
        for point in plan:
            # Use measured state as each segment's start to avoid a discontinuity
            # when the preceding point settled within a nonzero tolerance.
            observed = arm.observation(max_age_sec=settings.state_timeout_sec)
            segment_start = dict(observed.position)
            validate_pose(segment_start, config)
            if any(abs(segment_start[n] - previous[n]) > settings.tracking_tolerance_rad for n in start):
                raise RuntimeError("開始前に姿勢が変化しました")
            target = point["target"]
            hold_names = [n for n in start if abs(target[n] - previous[n]) < 1e-12]
            duration = max(point["duration_sec"], max(
                1.875 * abs(target[j.name] - segment_start[j.name]) /
                min(settings.speed_rad_s, j.velocity_limit, j.max_command_step * settings.rate_hz)
                for j in config.joints
            ))
            began = now()
            settled_since = None
            while True:
                elapsed = now() - began
                observation = arm.observation(max_age_sec=settings.state_timeout_sec)
                measured = observation.position
                validate_pose(measured, config)
                status = arm.status()
                if status.faulted or status.mode != "LEROBOT" or status.control_owner != owner:
                    raise RuntimeError("制御権を失ったかFAULTへ移行しました")
                command = interpolate(segment_start, target, elapsed / duration)
                report["samples"].append({"point": point["name"], "elapsed_sec": elapsed,
                    "timestamp_sec": observation.timestamp_sec, "command": command,
                    "position": dict(measured), "velocity": dict(observation.velocity),
                    "effort": dict(observation.effort)})
                if any(abs(measured[n] - start[n]) > settings.max_start_displacement_rad for n in start):
                    raise RuntimeError("実測変位が開始姿勢からの上限を超えました")
                if any(abs(measured[n] - segment_start[n]) > settings.hold_tolerance_rad for n in hold_names):
                    raise RuntimeError("保持対象の関節が許容範囲を超えて動きました")
                if any(abs(measured[n] - command[n]) > settings.tracking_tolerance_rad for n in start):
                    raise RuntimeError("目標と実測の追従誤差が上限を超えました")
                if elapsed > duration + settings.timeout_sec:
                    raise TimeoutError(f"{point['name']}: 到達タイムアウト")
                arm.send_joint_positions(command)
                reached = elapsed >= duration and all(
                    abs(measured[n] - target[n]) <= settings.position_tolerance_rad and
                    math.isfinite(observation.velocity.get(n, math.inf)) and
                    abs(observation.velocity.get(n, math.inf)) <= settings.settle_velocity_rad_s
                    for n in start
                )
                settled_since = (now() if settled_since is None else settled_since) if reached else None
                if settled_since is not None and now() - settled_since >= settings.settle_time_sec:
                    report["results"].append({"name": point["name"], "elapsed_sec": elapsed,
                        "target": target, "measured": dict(measured)})
                    print(f"到達: {point['name']} ({elapsed:.2f}秒)", flush=True)
                    break
                wait(1.0 / settings.rate_hz)
            previous = target
        arm.release_control()
        acquired = False
        report["status"] = "completed"
    except BaseException as exc:
        report["status"] = "aborted"
        report["error"] = str(exc)
        if acquired:
            # Hold only a fresh valid observation; never replay an old target.
            try:
                measured = arm.observation(max_age_sec=settings.state_timeout_sec).position
                validate_pose(measured, config)
                arm.send_joint_positions(measured)
            except Exception:
                pass
            try:
                arm.stop(f"PTP中断: {exc}")
            except Exception as stop_error:
                report["stop_error"] = str(stop_error)
        raise


def main(argv=None):
    parser = argparse.ArgumentParser(description="関節角度PTP。既定は計画表示のみ。MoveIt不要。")
    parser.add_argument("--config", required=True, help="followerと同じ校正済みアームYAML")
    parser.add_argument("--points", required=True, help="PTP目標点YAML")
    parser.add_argument("--namespace", default="/follower")
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--output", help="計画・結果・時系列のJSON保存先")
    args = parser.parse_args(argv)
    output = Path(args.output or f"diagnostics/ptp_{datetime.now():%Y%m%d_%H%M%S_%f}.json")
    output.parent.mkdir(parents=True, exist_ok=True)
    report = {"status": "initializing", "results": [], "samples": []}
    exit_code = 0
    try:
        config = load_arm_config(args.config)
        settings, points = load_program(args.points)
        if config.read_only:
            raise ValueError("PTPにはフォロワー設定を指定してください")
        from dynamixel_arm_api import ArmClient
        owner = f"ptp_{uuid4().hex[:8]}"
        with ArmClient(namespace=args.namespace, owner=owner, joint_names=config.joint_names,
                       state_topic="hardware/joint_states") as arm:
            arm.wait_until_ready()
            start = arm.observation(max_age_sec=settings.state_timeout_sec).position
            plan = build_plan(config, settings, points, start)
            report.update(start=start, settings=asdict(settings), plan=plan, status="planned")
            print(json.dumps({"start_rad": start, "plan": plan}, ensure_ascii=False, indent=2))
            if args.execute:
                execute_plan(arm, config, settings, plan, start, report, owner)
            else:
                print("計画のみ。指令・制御権取得なし。実行時は --execute を指定してください。")
    except KeyboardInterrupt:
        report.update(status="aborted", error="KeyboardInterrupt")
        exit_code = 130
    except Exception as exc:
        report.update(status="aborted", error=str(exc))
        print(f"PTP中断: {exc}")
        exit_code = 1
    finally:
        output.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"記録: {output}")
    return exit_code


def cli():
    raise SystemExit(main())
