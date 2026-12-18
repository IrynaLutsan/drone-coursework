from collections import deque
import math
import random

from drone_mission.core.planners import (AStarPlanner, create_planner, GridPlanner,
                                         PLANNERS)
import numpy as np
import pytest

VARIANT = {'heuristic': 'manhattan', 'connectivity': 4, 'weight': 1.0}


def solve(blocked, start, goal, unknown=None, **options):
    blocked = np.array(blocked, dtype=bool)
    unknown = np.zeros_like(blocked) if unknown is None else np.array(unknown, dtype=bool)
    return create_planner('astar', **{**VARIANT, **options}).plan(
        blocked, unknown, start, goal)


def shortest_by_bfs(blocked, start, goal):
    distance, queue = {start: 0}, deque([start])
    while queue:
        row, col = queue.popleft()
        for step in ((row + 1, col), (row - 1, col), (row, col + 1), (row, col - 1)):
            if (0 <= step[0] < blocked.shape[0] and 0 <= step[1] < blocked.shape[1]
                    and not blocked[step] and step not in distance):
                distance[step] = distance[row, col] + 1
                queue.append(step)
    return distance.get(goal)


def test_path_uses_only_horizontal_and_vertical_moves():
    result = solve(np.zeros((10, 10)), (0, 0), (7, 5))
    assert result.cells[0] == (0, 0) and result.cells[-1] == (7, 5)
    assert result.cost == 12 and len(result.cells) == 13
    assert all(abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1
               for a, b in zip(result.cells, result.cells[1:]))


def test_path_is_optimal_on_random_maps():
    generator = random.Random(10)
    for _ in range(60):
        blocked = np.array([[generator.random() < 0.3 for _ in range(15)]
                            for _ in range(15)])
        blocked[0, 0] = blocked[14, 14] = False
        expected = shortest_by_bfs(blocked, (0, 0), (14, 14))
        result = solve(blocked, (0, 0), (14, 14))
        assert result.found == (expected is not None)
        if expected is not None:
            assert result.cost == expected
            assert not any(blocked[cell] for cell in result.cells)


def test_heuristic_expands_fewer_cells_than_dijkstra():
    blocked = np.zeros((40, 40))
    astar = solve(blocked, (20, 5), (20, 35))
    dijkstra = solve(blocked, (20, 5), (20, 35), heuristic='zero')
    assert astar.cost == dijkstra.cost
    assert astar.expanded < dijkstra.expanded


def test_no_path_through_closed_wall():
    blocked = np.zeros((5, 5))
    blocked[:, 2] = 1
    result = solve(blocked, (2, 0), (2, 4))
    assert not result.found and result.cost == math.inf
    assert result.expanded == 10


@pytest.mark.parametrize('start, goal', [((0, 1), (2, 2)), ((2, 2), (0, 1)),
                                         ((-1, 0), (2, 2)), ((0, 0), (3, 0))])
def test_blocked_or_outside_endpoint_gives_no_path(start, goal):
    blocked = np.zeros((3, 3))
    blocked[0, 1] = 1
    assert not solve(blocked, start, goal).found


def test_start_equals_goal():
    assert solve(np.zeros((3, 3)), (1, 1), (1, 1)).cells == [(1, 1)]


def test_unknown_cells_are_avoided_when_detour_is_cheaper():
    unknown = np.zeros((3, 5))
    unknown[1, 1:4] = 1
    blocked = np.zeros((3, 5))
    assert (1, 2) not in solve(blocked, (1, 0), (1, 4), unknown, unknown_cost=5.0).cells
    assert (1, 2) in solve(blocked, (1, 0), (1, 4), unknown, unknown_cost=1.0).cells


def test_eight_connected_path_does_not_cut_corner():
    blocked = np.zeros((2, 2))
    blocked[0, 1] = 1
    options = {'heuristic': 'octile', 'connectivity': 8}
    assert solve(blocked, (0, 0), (1, 1), **options).cells == [(0, 0), (1, 0), (1, 1)]
    blocked[0, 1] = 0
    assert solve(blocked, (0, 0), (1, 1), **options).cost == pytest.approx(math.sqrt(2))
    assert solve(blocked, (0, 0), (1, 1), heuristic='euclidean', connectivity=8).found


@pytest.mark.parametrize('options', [
    {'heuristic': 'unknown'}, {'connectivity': 6}, {'unknown_cost': 0.5},
    {'heuristic': 'manhattan', 'connectivity': 8}])
def test_invalid_configuration_is_rejected(options):
    with pytest.raises(ValueError):
        AStarPlanner(**options)


def test_algorithm_can_be_replaced_by_name(monkeypatch):
    class Stub(GridPlanner):
        def plan(self, blocked, unknown, start, goal):
            return 'stub'

    monkeypatch.setitem(PLANNERS, 'stub', Stub)
    assert create_planner('stub').plan(None, None, None, None) == 'stub'
    with pytest.raises(ValueError):
        create_planner('missing')
