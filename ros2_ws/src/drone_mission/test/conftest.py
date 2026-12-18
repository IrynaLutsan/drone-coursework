from drone_mission.core.grid_map import FREE, GridMap, OCCUPIED
import numpy as np
import pytest

# walls of maze.sdf around the start: (x1, y1, x2, y2)
MAZE_WALLS = ((-1, -1, 10, -1), (-1, -1, -1, 7), (-1, 4, 1, 4), (2, 7, 10, 7),
              (5, 2, 5, 7), (10, -1, 10, 7))


def empty_grid(rows=20, cols=20, resolution=1.0, origin=(0.0, 0.0)):
    return GridMap(np.full((rows, cols), FREE, dtype=np.int8), resolution, *origin)


@pytest.fixture
def maze():
    grid = empty_grid(260, 280, 0.05, (-2.0, -2.0))
    for x1, y1, x2, y2 in MAZE_WALLS:
        row0, col0 = grid.world_to_cell(x1 - 0.1 * (x1 == x2), y1 - 0.1 * (y1 == y2))
        row1, col1 = grid.world_to_cell(x2 + 0.1 * (x1 == x2), y2 + 0.1 * (y1 == y2))
        grid.data[row0:row1 + 1, col0:col1 + 1] = OCCUPIED
    return grid
