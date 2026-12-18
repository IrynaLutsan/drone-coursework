from conftest import empty_grid
from drone_mission.core.grid_map import (blocked_mask, fill_gaps, inflate, line_cells,
                                         nearest_free_cell, segment_is_free, UNKNOWN)
import numpy as np
import pytest


def test_world_to_cell_uses_floor_for_negative_coordinates():
    grid = empty_grid(40, 40, 0.5, (-10.0, -10.0))
    assert grid.world_to_cell(-10.0, -10.0) == (0, 0)
    assert grid.world_to_cell(-0.01, 0.49) == (20, 19)


def test_cell_center_maps_back_to_same_cell():
    grid = empty_grid(50, 50, 0.05, (-1.23, 0.7))
    for cell in ((0, 0), (13, 41), (49, 49)):
        assert grid.world_to_cell(*grid.cell_to_world(cell)) == cell


def test_contains_rejects_cells_outside():
    grid = empty_grid(3, 4)
    assert grid.contains((2, 3))
    assert not grid.contains((3, 0))
    assert not grid.contains((0, -1))


def test_with_occupied_does_not_change_source():
    grid = empty_grid(5, 5)
    changed = grid.with_occupied([(2, 2), (99, 99)])
    assert changed.occupied_mask().sum() == 1
    assert not grid.occupied_mask().any()


def test_expanded_keeps_world_position_and_adds_unknown():
    grid = empty_grid(4, 4).with_occupied([(1, 2)])
    bigger = grid.expanded([(-3.0, 1.0), (6.0, 1.0)], 1.0)
    assert bigger.occupied_mask()[bigger.world_to_cell(2.5, 1.5)]
    assert bigger.data[bigger.world_to_cell(-3.0, 1.0)] == UNKNOWN
    assert grid.expanded([(2.0, 2.0)], 0.5) is grid


def test_inflate_is_round():
    mask = np.zeros((11, 11), dtype=bool)
    mask[5, 5] = True
    result = inflate(mask, 3)
    assert result[5, 8] and result[8, 5]
    assert not result[8, 8]
    assert not result[5, 9]


def test_inflate_at_border_and_zero_radius():
    mask = np.zeros((4, 4), dtype=bool)
    mask[0, 0] = True
    assert inflate(mask, 0).sum() == 1
    assert inflate(mask, 10).all()
    with pytest.raises(ValueError):
        inflate(mask, -1)


def test_blocked_mask_respects_clearance_in_metres():
    grid = empty_grid(100, 100, 0.05).with_occupied([(50, 50)])
    blocked = blocked_mask(grid, 0.8)
    free = np.argwhere(~blocked)
    nearest = np.hypot(free[:, 0] - 50, free[:, 1] - 50).min() * 0.05
    assert nearest > 0.8


def test_nearest_free_cell():
    blocked = np.ones((9, 9), dtype=bool)
    assert nearest_free_cell(blocked, (4, 4), 3) is None
    blocked[4, 6] = False
    assert nearest_free_cell(blocked, (4, 4), 3) == (4, 6)
    assert nearest_free_cell(blocked, (4, 4), 1) is None
    blocked[:] = True
    blocked[0, 0] = False
    assert nearest_free_cell(blocked, (3, 3), 3) is None


def test_line_through_corner_touches_both_neighbours():
    assert set(line_cells((0, 0), (1, 1))) == {(0, 0), (0, 1), (1, 0), (1, 1)}


@pytest.mark.parametrize('goal', [(3, 7), (-4, 2), (0, 5), (-6, -1), (0, 0)])
def test_line_is_connected_and_reaches_goal(goal):
    cells = line_cells((0, 0), goal)
    assert cells[0] == (0, 0) and cells[-1] == goal
    for a, b in zip(cells, cells[1:]):
        assert max(abs(a[0] - b[0]), abs(a[1] - b[1])) <= 1


def test_segment_does_not_slip_between_diagonal_obstacles():
    blocked = np.zeros((3, 3), dtype=bool)
    blocked[0, 1] = blocked[1, 0] = True
    assert not segment_is_free(blocked, (0, 0), (1, 1))
    assert segment_is_free(blocked, (2, 0), (2, 2))


def test_fill_gaps_closes_stripes_but_not_unknown_area():
    grid = empty_grid(20, 20)
    grid.data[5, 3:12] = UNKNOWN
    grid.data[12:, :] = UNKNOWN
    grid.data[2, 15], grid.data[2, 16] = UNKNOWN, 100
    filled = fill_gaps(grid)
    assert not filled.unknown_mask()[5].any()
    assert filled.unknown_mask()[12:].all()
    assert filled.data[2, 15] == UNKNOWN
    assert grid.data[5, 5] == UNKNOWN
