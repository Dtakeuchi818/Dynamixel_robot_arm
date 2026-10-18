"""Freshness checks on the API used by PTP, without starting a ROS node."""

from threading import Lock
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from dynamixel_arm_api.client import ArmClient


def client(received_at):
    arm = object.__new__(ArmClient)
    arm._lock = Lock()
    arm._observation_received_at = received_at
    arm._latest_joint_state = SimpleNamespace(
        name=["joint_2"], position=[0.4], velocity=[0.0], effort=[0.1],
        header=SimpleNamespace(stamp=SimpleNamespace(sec=5, nanosec=0)),
    )
    return arm


def test_fresh_observation_preserves_named_joint_data():
    with patch("dynamixel_arm_api.client.monotonic", return_value=10.0):
        observed = client(9.9).observation(max_age_sec=0.3)
    assert observed.position == {"joint_2": 0.4}
    assert observed.timestamp_sec == 5.0


def test_stale_observation_is_rejected_even_if_it_contains_valid_positions():
    with patch("dynamixel_arm_api.client.monotonic", return_value=10.0):
        with pytest.raises(TimeoutError):
            client(9.0).observation(max_age_sec=0.3)
