"""velocity commands along a polyline"""
from dataclasses import dataclass
import math

from .geometry import distance


@dataclass(frozen=True)
class TrackingConfig:
    max_speed: float = 0.5
    min_speed: float = 0.1
    approach_gain: float = 0.6
    cross_track_gain: float = 0.8
    corner_tolerance: float = 0.15


def limit(vector, max_norm):
    norm = math.hypot(*vector)
    if norm <= max_norm or norm == 0.0:
        return vector
    return vector[0] * max_norm / norm, vector[1] * max_norm / norm


class PathTracker:
    def __init__(self, config, points):
        if len(points) < 2:
            raise ValueError('Шлях має містити щонайменше дві точки')
        self._config = config
        self._points = [tuple(point) for point in points]
        self._index = 1

    @property
    def remaining_points(self):
        return self._points[self._index:]

    def command(self, position):
        self._advance(position)
        config = self._config
        start, target = self._points[self._index - 1], self._points[self._index]
        to_target = (target[0] - position[0], target[1] - position[1])
        remaining = math.hypot(*to_target)
        speed = min(config.max_speed,
                    max(config.min_speed, config.approach_gain * remaining))
        length = distance(start, target)
        if length < 1e-6 or self._index == len(self._points) - 1 and remaining < 0.5:
            if remaining < 1e-6:
                return 0.0, 0.0
            return limit((to_target[0] / remaining * speed,
                          to_target[1] / remaining * speed), config.max_speed)
        along = ((target[0] - start[0]) / length, (target[1] - start[1]) / length)
        side = (-along[1], along[0])
        offset = ((position[0] - start[0]) * side[0]
                  + (position[1] - start[1]) * side[1])
        correction = -config.cross_track_gain * offset
        return limit((along[0] * speed + side[0] * correction,
                      along[1] * speed + side[1] * correction), config.max_speed)

    def _advance(self, position):
        while self._index < len(self._points) - 1:
            start, target = self._points[self._index - 1], self._points[self._index]
            length = distance(start, target)
            passed = length < 1e-6 or (
                (position[0] - start[0]) * (target[0] - start[0])
                + (position[1] - start[1]) * (target[1] - start[1])) / length >= length
            if not passed and distance(position, target) > self._config.corner_tolerance:
                return
            self._index += 1
