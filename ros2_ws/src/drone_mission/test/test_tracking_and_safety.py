import math

from conftest import empty_grid
from drone_mission.core.path_tracking import limit, PathTracker, TrackingConfig
from drone_mission.core.safety import (critical_reason, minimum_range, SafetyConfig,
                                       sector_minimum, stale_source)
from drone_mission.core.scan_overlay import ScanOverlay
import numpy as np
import pytest


def simulate(points, position, config, steps=3000, dt=0.05):
    tracker = PathTracker(config, points)
    track = [position]
    for _ in range(steps):
        vx, vy = tracker.command(position)
        assert math.hypot(vx, vy) <= config.max_speed + 1e-9
        position = (position[0] + vx * dt, position[1] + vy * dt)
        track.append(position)
        if math.dist(position, points[-1]) < 0.05:
            break
    return track


@pytest.mark.parametrize('speed', [0.3, 0.5, 0.7])
def test_tracker_reaches_goal_within_speed_limit(speed):
    points = [(0, 0), (3, 0), (3, 2), (5, 3)]
    track = simulate(points, (0.0, 0.0), TrackingConfig(max_speed=speed))
    assert math.dist(track[-1], points[-1]) < 0.05


def test_tracker_returns_to_line():
    track = simulate([(0, 0), (6, 0)], (0.0, 0.5), TrackingConfig())
    assert all(abs(y) < 0.1 for x, y in track if x > 3.0)


def test_tracker_slows_down_near_target():
    tracker = PathTracker(TrackingConfig(), [(0, 0), (4, 0)])
    assert math.hypot(*tracker.command((1.0, 0.0))) == pytest.approx(0.5)
    assert math.hypot(*tracker.command((3.7, 0.0))) == pytest.approx(0.18)
    assert math.hypot(*tracker.command((3.95, 0.0))) == pytest.approx(0.1)
    assert tracker.command((4.0, 0.0)) == (0.0, 0.0)


def test_tracker_skips_passed_and_duplicate_points():
    tracker = PathTracker(TrackingConfig(), [(0, 0), (1, 0), (1, 0), (1, 2)])
    tracker.command((1.2, 0.1))
    assert tracker.remaining_points == [(1, 2)]
    with pytest.raises(ValueError):
        PathTracker(TrackingConfig(), [(0, 0)])


def test_limit_keeps_direction():
    assert limit((3.0, 4.0), 1.0) == pytest.approx((0.6, 0.8))
    assert limit((0.0, 0.0), 1.0) == (0.0, 0.0)


def test_minimum_range_ignores_invalid_values():
    values = [math.inf, math.nan, 0.01, 2.0, 1.5, 11.0]
    assert minimum_range(values, 0.08, 10.0) == 1.5
    assert minimum_range([math.inf], 0.08, 10.0) == math.inf


def test_sector_minimum_handles_angle_wrap():
    angles = np.radians([-179.0, 0.0, 179.0])
    ranges = np.array([0.5, 0.2, 0.6])
    assert sector_minimum(angles, ranges, math.pi, math.radians(10)) == 0.5
    assert sector_minimum(angles, ranges, math.pi / 2, 0.1) == math.inf


def test_critical_reason():
    config = SafetyConfig()
    fresh = {'scan': 0.1, 'odometry': 0.0}
    assert critical_reason(fresh, 1.0, config) == ''
    assert critical_reason(fresh, 0.3, config) == 'critical_distance'
    assert critical_reason({**fresh, 'scan': 2.5}, 1.0, config) == 'data_lost:scan'
    assert stale_source({'tf': None}, 1.0) == 'tf'


def scan_of(points, sensor=(0.0, 0.0)):
    angles = np.radians(np.arange(-180, 180))
    ranges = np.full(len(angles), 8.0)
    for x, y in points:
        index = round(math.degrees(math.atan2(y - sensor[1], x - sensor[0]))) + 180
        ranges[index % 360] = math.hypot(x - sensor[0], y - sensor[1])
    return np.array(points, dtype=float).reshape(-1, 2), angles, ranges


def test_overlay_confirms_and_clears_obstacle():
    grid = empty_grid(200, 200, 0.05, (-5.0, -5.0))
    overlay = ScanOverlay()
    for step in range(3):
        assert overlay.confirmed_points() == []
        overlay.update(grid, (0.0, 0.0), *scan_of([(3.0, 0.02)]))
    assert overlay.apply(grid).occupied_mask().sum() == 1
    for _ in range(3):
        overlay.update(grid, (0.0, 0.0), *scan_of([]))
    assert overlay.confirmed_points() == []


def test_overlay_ignores_known_walls_and_far_hits():
    grid = empty_grid(400, 400, 0.05, (-10.0, -10.0))
    grid = grid.with_occupied([grid.world_to_cell(3.0, 0.0)])
    overlay = ScanOverlay(confirm_hits=1, max_range=5.0)
    overlay.update(grid, (0.0, 0.0), *scan_of([(3.1, 0.0), (0.0, 6.0)]))
    assert overlay.confirmed_points() == []
