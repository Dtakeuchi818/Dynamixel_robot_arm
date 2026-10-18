"""PTP limits, timing and failure handling without ROS nodes or hardware."""

import math
from types import SimpleNamespace

import pytest

from dynamixel_arm_tools.ptp import Settings, build_plan, execute_plan, interpolate, load_program


def config():
    return SimpleNamespace(joint_names=("joint_1", "joint_2"), joints=[
        SimpleNamespace(name=name, lower_limit=-1.0, upper_limit=1.0,
                        velocity_limit=0.1, max_command_step=0.01)
        for name in ("joint_1", "joint_2")
    ])


def test_relative_points_use_initial_pose_not_previous_point():
    start = {"joint_1": 0.2, "joint_2": 0.3}
    plan = build_plan(config(), Settings(), [
        {"offset_deg": {"joint_2": 0.5}}, {"offset_deg": {}},
        {"offset_deg": {"joint_2": -0.5}},
    ], start)
    assert plan[0]["target"]["joint_2"] == pytest.approx(0.3 + math.radians(0.5))
    assert plan[1]["target"] == start
    assert plan[2]["target"]["joint_2"] == pytest.approx(0.3 - math.radians(0.5))
    assert all(point["target"]["joint_1"] == 0.2 for point in plan)


@pytest.mark.parametrize("point", [
    {"offset_deg": {"unknown": 0}},
    {"offset_deg": {"joint_2": float("nan")}},
    {"offset_deg": {"joint_2": 10}},
    {"positions_deg": {"joint_2": 180}},
    {"offset_deg": {}, "positions_deg": {}},
    {"offset_deg": {}, "duration_sec": 0.001},
])
def test_invalid_targets_rejected_before_control(point):
    with pytest.raises(ValueError):
        build_plan(config(), Settings(), [point], {"joint_1": 0.0, "joint_2": 0.0})


def test_peak_interpolation_speed_is_bounded():
    start = {"joint_1": 0.0, "joint_2": 0.0}
    settings = Settings(speed_rad_s=0.001)
    point = build_plan(config(), settings, [{"offset_deg": {"joint_2": 0.5}}], start)[0]
    duration = point["duration_sec"]
    samples = [interpolate(start, point["target"], i / 1000)["joint_2"] for i in range(1001)]
    assert max((b - a) / (duration / 1000) for a, b in zip(samples, samples[1:])) <= settings.speed_rad_s
    assert interpolate(start, point["target"], 1) == point["target"]


def test_absolute_degrees_and_explicit_duration():
    start = {"joint_1": 0.2, "joint_2": math.radians(30.0)}
    point = build_plan(config(), Settings(max_start_displacement_rad=0.1), [
        {"positions_deg": {"joint_2": 31.0}, "duration_sec": 4.0},
    ], start)[0]
    assert point["target"]["joint_2"] == pytest.approx(math.radians(31.0))
    assert point["target"]["joint_1"] == 0.2
    assert point["duration_sec"] == 4.0


class FakeArm:
    def __init__(self, stale=False, drift=False, follow=True):
        self.t = 0.0
        self.position = {"joint_1": 0.0, "joint_2": 0.0}
        self.commands = []
        self.events = []
        self.stale = stale
        self.drift = drift
        self.follow = follow

    def acquire_control(self, timeout_sec):
        self.events.append("acquire")

    def release_control(self):
        self.events.append("release")

    def stop(self, reason):
        self.events.append("stop")

    def status(self):
        return SimpleNamespace(mode="LEROBOT", control_owner="test", ready=True, faulted=False)

    def observation(self, max_age_sec):
        if self.stale:
            raise TimeoutError("stale")
        position = dict(self.position)
        if self.drift and self.t > 0.2:
            position["joint_1"] += 0.008
        return SimpleNamespace(position=position, velocity={name: 0.0 for name in position},
                               effort={}, timestamp_sec=self.t)

    def send_joint_positions(self, positions):
        self.commands.append(dict(positions))
        if self.follow:
            self.position = dict(positions)

    def wait(self, seconds):
        self.t += seconds


def execute(arm, settings=Settings()):
    start = dict(arm.position)
    plan = build_plan(config(), settings, [
        {"name": "plus", "offset_deg": {"joint_2": 0.5}},
        {"name": "start", "offset_deg": {}},
    ], start)
    report = {"samples": [], "results": []}
    execute_plan(arm, config(), settings, plan, start, report, "test", now=lambda: arm.t, wait=arm.wait)
    return report


def test_execution_waits_for_settling_and_returns_to_start():
    arm = FakeArm()
    report = execute(arm)
    assert report["status"] == "completed"
    assert arm.events == ["acquire", "release"]
    assert len(report["results"]) == 2
    assert all(r["elapsed_sec"] >= 1.5 for r in report["results"])
    assert arm.position == {"joint_1": 0.0, "joint_2": 0.0}
    assert all(p["joint_1"] == 0.0 for p in arm.commands)


@pytest.mark.parametrize("kwargs, error", [
    ({"stale": True}, TimeoutError), ({"drift": True}, RuntimeError),
    ({"follow": False}, TimeoutError),
])
def test_failure_stops_instead_of_proceeding_to_next_point(kwargs, error):
    arm = FakeArm(**kwargs)
    with pytest.raises(error):
        execute(arm, Settings(timeout_sec=0.5))
    assert "stop" in arm.events
    assert "release" not in arm.events


def test_settings_validation(tmp_path):
    path = tmp_path / "bad.yaml"
    path.write_text("settings: {speed_rad_s: -1}\npoints: [{offset_deg: {}}]\n")
    with pytest.raises(ValueError):
        load_program(path)
