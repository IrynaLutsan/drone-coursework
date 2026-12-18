"""full planning cycle: map, start and goal to waypoints in metres"""
from dataclasses import dataclass, field
import math

from .geometry import count_moves, count_turns, path_length
from .grid_map import (blocked_mask, fill_gaps, line_cells, nearest_free_cell,
                       segment_is_free)
from .smoothing import smooth


@dataclass
class Plan:
    points: list = field(default_factory=list)
    reason: str = ''
    expanded: int = 0
    raw_length: float = 0.0
    length: float = 0.0
    straight_moves: int = 0
    diagonal_moves: int = 0
    turns: int = 0
    smoothing_passes: int = 0

    @property
    def found(self):
        return bool(self.points)


class PathPlanningService:
    def __init__(self, planner, clearance, smoothing='until_stable',
                 escape_radius=0.6, map_margin=2.0):
        self._planner = planner
        self._clearance = clearance
        self._smoothing = smoothing
        self._escape_radius = escape_radius
        self._map_margin = map_margin

    def plan(self, grid, start, goal):
        grid = fill_gaps(grid.expanded([start, goal], self._map_margin))
        occupied = grid.occupied_mask()
        blocked = blocked_mask(grid, self._clearance)
        start_cell, goal_cell = grid.world_to_cell(*start), grid.world_to_cell(*goal)
        if occupied[start_cell]:
            return Plan(reason='start_occupied')
        if blocked[goal_cell]:
            return Plan(reason='goal_blocked')

        # drift may put the drone inside the clearance zone, leave it first
        entry = start_cell
        if blocked[start_cell]:
            radius = math.ceil(self._escape_radius / grid.resolution)
            entry = nearest_free_cell(blocked, start_cell, radius)
            if entry is None or not segment_is_free(occupied, start_cell, entry):
                return Plan(reason='start_blocked')

        result = self._planner.plan(blocked, grid.unknown_mask(), entry, goal_cell)
        if not result.found:
            return Plan(reason='no_path', expanded=result.expanded)

        # unknown cells are not shortcut, only a* accounts for their cost
        cells, passes = smooth(result.cells, blocked | grid.unknown_mask(),
                               self._smoothing)
        points = [grid.cell_to_world(cell) for cell in cells]
        points[-1] = tuple(goal)
        if entry == start_cell and len(points) > 1:
            points[0] = tuple(start)
        else:
            points.insert(0, tuple(start))
        straight, diagonal = count_moves(result.cells)
        return Plan(points=points, reason='ok', expanded=result.expanded,
                    raw_length=path_length(
                        [grid.cell_to_world(cell) for cell in result.cells]),
                    length=path_length(points), straight_moves=straight,
                    diagonal_moves=diagonal, turns=count_turns(points),
                    smoothing_passes=passes)


def path_is_blocked(grid, points, min_clearance):
    grid = grid.expanded(points, min_clearance)
    blocked = blocked_mask(grid, min_clearance)
    for a, b in zip(points, points[1:]):
        if any(blocked[cell] for cell in
               line_cells(grid.world_to_cell(*a), grid.world_to_cell(*b))):
            return True
    return False
