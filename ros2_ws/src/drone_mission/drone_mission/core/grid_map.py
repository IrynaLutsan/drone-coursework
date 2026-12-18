"""occupancy grid: coordinate conversion, inflation and line checks"""
from dataclasses import dataclass
import math

import numpy as np

FREE = 0
OCCUPIED = 100
UNKNOWN = -1


@dataclass(frozen=True)
class GridMap:
    data: np.ndarray
    resolution: float
    origin_x: float
    origin_y: float
    occupied_threshold: int = 50

    @property
    def shape(self):
        return self.data.shape

    def world_to_cell(self, x, y):
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        return row, col

    def cell_to_world(self, cell):
        row, col = cell
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)

    def contains(self, cell):
        return 0 <= cell[0] < self.shape[0] and 0 <= cell[1] < self.shape[1]

    def occupied_mask(self):
        return self.data >= self.occupied_threshold

    def unknown_mask(self):
        return self.data < 0

    def with_occupied(self, cells):
        data = self.data.copy()
        for cell in cells:
            if self.contains(cell):
                data[cell] = OCCUPIED
        return GridMap(data, self.resolution, self.origin_x, self.origin_y,
                       self.occupied_threshold)

    def expanded(self, points, margin):
        rows, cols = self.shape
        cells = [self.world_to_cell(x + sx * margin, y + sy * margin)
                 for x, y in points for sx in (-1, 1) for sy in (-1, 1)]
        top = max(0, -min(c[0] for c in cells))
        left = max(0, -min(c[1] for c in cells))
        bottom = max(0, max(c[0] for c in cells) - rows + 1)
        right = max(0, max(c[1] for c in cells) - cols + 1)
        if not any((top, left, bottom, right)):
            return self
        data = np.pad(self.data, ((top, bottom), (left, right)),
                      constant_values=UNKNOWN)
        return GridMap(data, self.resolution,
                       self.origin_x - left * self.resolution,
                       self.origin_y - top * self.resolution,
                       self.occupied_threshold)


def inflate(mask, radius_cells):
    if radius_cells < 0:
        raise ValueError('Радіус розширення не може бути від\'ємним')
    result = mask.copy()
    rows, cols = mask.shape
    reach = int(math.floor(radius_cells))
    for dr in range(-reach, reach + 1):
        for dc in range(-reach, reach + 1):
            if dr * dr + dc * dc > radius_cells * radius_cells:
                continue
            if abs(dr) >= rows or abs(dc) >= cols:
                continue
            target = result[max(0, dr):rows + min(0, dr),
                            max(0, dc):cols + min(0, dc)]
            target |= mask[max(0, -dr):rows + min(0, -dr),
                           max(0, -dc):cols + min(0, -dc)]
    return result


def _neighbour_count(mask):
    padded = np.pad(mask.astype(np.int8), 1)
    total = sum(np.roll(padded, (dr, dc), axis=(0, 1))
                for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc)
    return total[1:-1, 1:-1]


def fill_gaps(grid, passes=4, min_free_neighbours=4):
    data = grid.data.copy()
    # a flat border of an unknown area has only 3 free neighbours, so it does not shrink
    near_wall = _neighbour_count(grid.occupied_mask()) > 0
    for _ in range(passes):
        free = (data >= 0) & (data < grid.occupied_threshold)
        gaps = (data < 0) & ~near_wall & (_neighbour_count(free) >= min_free_neighbours)
        if not gaps.any():
            break
        data[gaps] = FREE
    return GridMap(data, grid.resolution, grid.origin_x, grid.origin_y,
                   grid.occupied_threshold)


def blocked_mask(grid, clearance):
    return inflate(grid.occupied_mask(), clearance / grid.resolution)


def nearest_free_cell(blocked, start, max_radius_cells):
    rows, cols = blocked.shape
    row0, row1 = max(0, start[0] - max_radius_cells), start[0] + max_radius_cells + 1
    col0, col1 = max(0, start[1] - max_radius_cells), start[1] + max_radius_cells + 1
    free = np.argwhere(~blocked[row0:min(rows, row1), col0:min(cols, col1)])
    if len(free) == 0:
        return None
    free += (row0, col0)
    distance = np.hypot(free[:, 0] - start[0], free[:, 1] - start[1])
    best = int(np.argmin(distance))
    if distance[best] > max_radius_cells:
        return None
    return int(free[best][0]), int(free[best][1])


def line_cells(start, goal):
    row, col = start
    d_row, d_col = abs(goal[0] - row), abs(goal[1] - col)
    s_row = 1 if goal[0] > row else -1
    s_col = 1 if goal[1] > col else -1
    cells = [(row, col)]
    i_row = i_col = 0
    while i_row < d_row or i_col < d_col:
        decision = (1 + 2 * i_col) * d_row - (1 + 2 * i_row) * d_col
        if decision == 0:
            # the line passes exactly through a corner, so both neighbours are checked
            cells += [(row + s_row, col), (row, col + s_col)]
            row, col = row + s_row, col + s_col
            i_row, i_col = i_row + 1, i_col + 1
        elif decision < 0:
            col, i_col = col + s_col, i_col + 1
        else:
            row, i_row = row + s_row, i_row + 1
        cells.append((row, col))
    return cells


def segment_is_free(forbidden, start, goal):
    return not any(forbidden[cell] for cell in line_cells(start, goal))
