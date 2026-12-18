from conftest import empty_grid
from drone_mission.core.geometry import (count_moves, count_turns, path_length,
                                         rotate_by_quaternion)
from drone_mission.core.grid_map import segment_is_free
from drone_mission.core.path_planning import path_is_blocked, PathPlanningService
from drone_mission.core.planners import create_planner
from drone_mission.core.route import Route
from drone_mission.core.smoothing import remove_collinear, shortcut_pass, smooth
import numpy as np
import pytest

ROUTE = Route.from_flat([5.2, 1.1, 7.8, 0.2, 8.2, 0.0, 5.8, 0.0, 4.0, 0.8])


def make_service(clearance=0.8, **options):
    return PathPlanningService(create_planner('astar'), clearance, **options)


def clearance_of(grid, points):
    obstacles = np.array([grid.cell_to_world(c) for c in np.argwhere(grid.occupied_mask())])
    best = np.inf
    for a, b in zip(points, points[1:]):
        for ratio in np.linspace(0, 1, 50):
            x, y = a[0] + (b[0] - a[0]) * ratio, a[1] + (b[1] - a[1]) * ratio
            best = min(best, np.hypot(obstacles[:, 0] - x, obstacles[:, 1] - y).min())
    return best


def test_variant_route_is_planned_with_clearance(maze):
    service = make_service()
    position = (0.0, 0.0)
    for target in ROUTE.targets(position):
        plan = service.plan(maze, position, target)
        assert plan.found, plan.reason
        assert plan.points[0] == position and plan.points[-1] == target
        assert plan.diagonal_moves == 0
        assert plan.length <= plan.raw_length + 0.1
        assert clearance_of(maze, plan.points) > 0.8 - 0.05
        position = target


def test_assigned_points_need_correction(maze):
    assert make_service().plan(maze, (0.0, 0.0), (8.2, -1.1)).reason == 'goal_blocked'
    assert make_service().plan(maze, (0.0, 0.0), (5.2, 1.4)).reason == 'goal_blocked'


def test_obstacle_on_path_causes_detour(maze):
    service = make_service()
    direct = service.plan(maze, (0.0, 0.0), (5.2, 1.1))
    row, col = maze.world_to_cell(2.6, 0.55)
    changed = maze.with_occupied([(row + r, col + c) for r in range(-3, 4)
                                  for c in range(-3, 4)])
    assert path_is_blocked(changed, direct.points, 0.6)
    detour = service.plan(changed, (0.0, 0.0), (5.2, 1.1))
    assert detour.found and detour.length > direct.length
    assert not path_is_blocked(changed, detour.points, 0.6)


def test_start_inside_clearance_zone_escapes(maze):
    plan = make_service().plan(maze, (2.0, -0.3), (4.0, 0.8))
    assert plan.found
    assert plan.points[0] == (2.0, -0.3)


def test_failure_reasons():
    grid = empty_grid(60, 60, 0.1)
    wall = grid.with_occupied([(row, 30) for row in range(60)])
    service = make_service(0.3, map_margin=0.0)
    assert service.plan(wall, (1.0, 3.0), (5.0, 3.0)).reason == 'no_path'
    assert service.plan(wall, (3.05, 3.0), (5.0, 3.0)).reason == 'start_occupied'
    strict = make_service(2.5, escape_radius=0.2, map_margin=0.0)
    assert strict.plan(wall, (2.0, 3.0), (5.9, 3.0)).reason == 'start_blocked'


def test_start_at_goal_gives_two_points():
    plan = make_service(0.3).plan(empty_grid(60, 60, 0.1), (3.0, 3.0), (3.02, 3.0))
    assert plan.points == [(3.0, 3.0), (3.02, 3.0)]


def test_remove_collinear_keeps_corners():
    assert remove_collinear([(0, 0), (0, 1), (0, 2), (1, 2), (2, 2)]) == [
        (0, 0), (0, 2), (2, 2)]
    assert remove_collinear([(0, 0), (0, 1)]) == [(0, 0), (0, 1)]


def test_smoothing_modes():
    stairs = [(0, 0)]
    for step in range(8):
        stairs += [(step, step + 1), (step + 1, step + 1)]
    free = np.zeros((10, 10), dtype=bool)
    assert smooth(stairs, free, 'none') == (remove_collinear(stairs), 0)
    assert smooth(stairs, free, 'once')[1] == 1
    assert smooth(stairs, free, 'until_stable')[0] == [(0, 0), (8, 8)]
    with pytest.raises(ValueError):
        smooth(stairs, free, 'twice')


def test_smoothing_until_stable_is_fixed_point_and_safe():
    blocked = np.zeros((20, 20), dtype=bool)
    blocked[5:15, 8:12] = True
    cells = create_planner('astar').plan(
        blocked, np.zeros_like(blocked), (10, 2), (10, 17)).cells
    result, _ = smooth(cells, blocked)
    assert shortcut_pass(result, blocked) == result
    assert all(segment_is_free(blocked, a, b) for a, b in zip(result, result[1:]))


def test_path_metrics():
    assert path_length([(0, 0), (3, 4), (3, 6)]) == 7
    assert path_length([(1, 1)]) == 0
    assert count_turns([(0, 0), (1, 0), (2, 0), (2, 1)]) == 1
    assert count_moves([(0, 0), (0, 1), (1, 2)]) == (1, 1)
    assert count_moves([]) == (0, 0)


def test_rotation_by_quaternion():
    half = np.sqrt(0.5)
    rotated = rotate_by_quaternion(np.array([[1.0, 0.0, 0.0]]), (0, 0, half, half))
    assert rotated[0] == pytest.approx([0.0, 1.0, 0.0])


def test_route_parsing():
    assert ROUTE.targets((1.0, 2.0))[0] == pytest.approx((6.2, 3.1))
    minus = Route.from_flat([1, 2, 3, 4, 5, 6, 7, 8], -1)
    assert minus.targets((0.0, 0.0))[0] == (-1.0, -2.0)
    for values, sign in (([1, 2, 3], 1), ([1, 2] * 3, 1), ([1, 2] * 4, 0)):
        with pytest.raises(ValueError):
            Route.from_flat(values, sign)
