"""Pure trajectory helpers kept independent of ROS for unit testing."""

from bisect import bisect_right
from math import isfinite


def seconds_from_duration(duration):
    return float(duration.sec) + float(duration.nanosec) * 1.0e-9


def validate_and_reorder(trajectory, expected_names, lower_limits, upper_limits):
    """Validate a JointTrajectory and return positions in hardware joint order."""
    names = list(trajectory.joint_names)
    if len(names) != len(expected_names) or set(names) != set(expected_names):
        raise ValueError('trajectory must contain each configured arm joint exactly once')
    if len(set(names)) != len(names):
        raise ValueError('trajectory contains duplicate joint names')
    if not trajectory.points:
        raise ValueError('trajectory contains no points')

    source_index = {name: index for index, name in enumerate(names)}
    reordered = []
    previous_time = -1.0
    for point in trajectory.points:
        if len(point.positions) != len(names):
            raise ValueError('every trajectory point must contain all joint positions')
        stamp = seconds_from_duration(point.time_from_start)
        if stamp < 0.0 or stamp <= previous_time:
            raise ValueError('time_from_start values must be non-negative and strictly increasing')
        positions = [float(point.positions[source_index[name]]) for name in expected_names]
        if not all(isfinite(value) for value in positions):
            raise ValueError('trajectory contains a non-finite joint position')
        for index, value in enumerate(positions):
            if value < lower_limits[index] or value > upper_limits[index]:
                raise ValueError(
                    f'{expected_names[index]}={value:.4f} is outside '
                    f'[{lower_limits[index]:.4f}, {upper_limits[index]:.4f}]')
        reordered.append((stamp, positions))
        previous_time = stamp
    return reordered


def sample_linear(points, elapsed, initial_positions):
    """Linearly sample reordered ``(time, positions)`` trajectory points."""
    if elapsed >= points[-1][0]:
        return list(points[-1][1])
    times = [item[0] for item in points]
    upper = bisect_right(times, elapsed)
    if upper == 0:
        start_time, start = 0.0, initial_positions
        end_time, end = points[0]
    else:
        start_time, start = points[upper - 1]
        end_time, end = points[upper]
    if end_time <= start_time:
        return list(end)
    ratio = (elapsed - start_time) / (end_time - start_time)
    ratio = min(1.0, max(0.0, ratio))
    return [a + ratio * (b - a) for a, b in zip(start, end)]
