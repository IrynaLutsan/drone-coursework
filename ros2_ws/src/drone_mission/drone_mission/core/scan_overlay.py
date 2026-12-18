"""obstacles seen by lidar that the slam map does not contain yet"""
import math

import numpy as np

from .grid_map import inflate


class ScanOverlay:
    def __init__(self, resolution=0.05, confirm_hits=3, max_hits=10,
                 wall_margin=0.15, max_range=8.0):
        self._resolution = resolution
        self._confirm_hits = confirm_hits
        self._max_hits = max_hits
        self._wall_margin = wall_margin
        self._max_range = max_range
        self._hits = {}

    def confirmed_points(self):
        return [((col + 0.5) * self._resolution, (row + 0.5) * self._resolution)
                for (row, col), hits in self._hits.items()
                if hits >= self._confirm_hits]

    def update(self, grid, sensor, hits, beam_angles, beam_ranges):
        self._decay(sensor, beam_angles, beam_ranges)
        if len(hits) == 0:
            return
        near = np.hypot(hits[:, 0] - sensor[0], hits[:, 1] - sensor[1])
        hits = hits[near <= self._max_range]
        known = inflate(grid.occupied_mask(), self._wall_margin / grid.resolution)
        cells = set()
        for x, y in hits:
            cell = grid.world_to_cell(x, y)
            if grid.contains(cell) and not known[cell]:
                cells.add((math.floor(y / self._resolution),
                           math.floor(x / self._resolution)))
        for cell in cells:
            self._hits[cell] = min(self._max_hits, self._hits.get(cell, 0) + 1)

    def apply(self, grid):
        return grid.with_occupied(
            [grid.world_to_cell(x, y) for x, y in self.confirmed_points()])

    def _decay(self, sensor, beam_angles, beam_ranges):
        if not self._hits or len(beam_angles) == 0:
            return
        order = np.argsort(beam_angles)
        angles, ranges = beam_angles[order], beam_ranges[order]
        for cell in list(self._hits):
            x = (cell[1] + 0.5) * self._resolution - sensor[0]
            y = (cell[0] + 0.5) * self._resolution - sensor[1]
            index = int(np.searchsorted(angles, math.atan2(y, x)))
            # neighbouring beams keep obstacle edges from vanishing due to angle rounding
            beams = ranges[np.arange(index - 1, index + 2) % len(angles)]
            if beams.min() > math.hypot(x, y) + 2 * self._resolution:
                self._hits[cell] -= 1
                if self._hits[cell] <= 0:
                    del self._hits[cell]
