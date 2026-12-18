"""random choice of a valid dynamic obstacle position"""
from dataclasses import dataclass

from .geometry import distance, path_length


@dataclass(frozen=True)
class PlacementRules:
    size: float = 0.3
    min_drone_distance: float = 1.5
    min_target_distance: float = 1.05
    min_wall_distance: float = 0.3
    attempts: int = 60


def point_along(points, offset):
    for a, b in zip(points, points[1:]):
        length = distance(a, b)
        if offset <= length and length > 0:
            ratio = offset / length
            return a[0] + (b[0] - a[0]) * ratio, a[1] + (b[1] - a[1]) * ratio
        offset -= length
    return points[-1]


def box_cells(grid, center, size):
    row0, col0 = grid.world_to_cell(center[0] - size / 2, center[1] - size / 2)
    row1, col1 = grid.world_to_cell(center[0] + size / 2, center[1] + size / 2)
    return [(row, col) for row in range(row0, row1 + 1)
            for col in range(col0, col1 + 1)]


def bypass_exists(service, grid, drone, targets):
    points = [drone, *targets]
    return all(service.plan(grid, a, b).found for a, b in zip(points, points[1:]))


def choose_position(grid, path, drone, targets, service, rules, rng):
    total = path_length(path)
    occupied = grid.occupied_mask()
    reach = rules.size / 2 + rules.min_wall_distance
    for _ in range(rules.attempts):
        center = point_along(path, rng.uniform(0.0, total))
        if distance(center, drone) < rules.min_drone_distance:
            continue
        if any(distance(center, t) < rules.min_target_distance for t in targets):
            continue
        around = [c for c in box_cells(grid, center, 2 * reach) if grid.contains(c)]
        if any(occupied[c] for c in around):
            continue
        candidate = grid.with_occupied(box_cells(grid, center, rules.size))
        if bypass_exists(service, candidate, drone, targets):
            return center
    return None
