from types import SimpleNamespace

from mycobot_hardware_bridge.trajectory import sample_linear, validate_and_reorder
import pytest


def duration(seconds):
    whole = int(seconds)
    return SimpleNamespace(sec=whole, nanosec=int((seconds - whole) * 1e9))


def trajectory(names, samples):
    points = [
        SimpleNamespace(positions=positions, time_from_start=duration(stamp))
        for stamp, positions in samples
    ]
    return SimpleNamespace(joint_names=names, points=points)


def test_reorders_by_joint_name():
    result = validate_and_reorder(
        trajectory(['j2', 'j1'], [(1.0, [0.2, 0.1])]),
        ['j1', 'j2'], [-1.0, -1.0], [1.0, 1.0])
    assert result == [(1.0, [0.1, 0.2])]


def test_rejects_limit_violation():
    with pytest.raises(ValueError, match='outside'):
        validate_and_reorder(
            trajectory(['j1'], [(1.0, [2.0])]), ['j1'], [-1.0], [1.0])


def test_interpolates_from_measured_start():
    assert sample_linear([(2.0, [1.0])], 1.0, [0.0]) == [0.5]


def test_interpolates_between_waypoints():
    assert sample_linear([(1.0, [1.0]), (3.0, [3.0])], 2.0, [0.0]) == [2.0]
