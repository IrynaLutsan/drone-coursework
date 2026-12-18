"""mission metrics from table 7 of the guidelines"""
from dataclasses import dataclass, field
import math

from .geometry import distance


@dataclass
class MissionMetrics:
    planned_length: float = 0.0
    raw_length: float = 0.0
    travelled: float = 0.0
    planning_times_ms: list = field(default_factory=list)
    expanded: int = 0
    replans: int = 0
    straight_moves: int = 0
    diagonal_moves: int = 0
    turns: int = 0
    min_range: float = math.inf
    max_speed: float = 0.0
    errors: list = field(default_factory=list)
    started: float = None
    finished: float = None
    success: bool = False
    failure: str = ''
    dynamic_obstacle: tuple = None
    _position: tuple = None

    def add_plan(self, plan):
        self.planned_length += plan['length']
        self.raw_length += plan['raw_length']
        self.planning_times_ms.append(plan['planning_ms'])
        self.expanded += plan['expanded']
        self.straight_moves += plan['straight_moves']
        self.diagonal_moves += plan['diagonal_moves']
        self.turns += plan['turns']

    def add_position(self, position, speed=0.0):
        self.max_speed = max(self.max_speed, speed)
        if self._position is None:
            self._position = position
            return
        step = distance(self._position, position)
        if step >= 0.01:
            self.travelled += step
            self._position = position

    def add_range(self, value):
        self.min_range = min(self.min_range, value)

    def summary(self):
        times, errors = self.planning_times_ms, self.errors
        duration = None
        if self.started is not None and self.finished is not None:
            duration = round(self.finished - self.started, 2)
        return {
            'success': self.success,
            'failure': self.failure,
            'dynamic_obstacle': self.dynamic_obstacle,
            'planned_length_m': round(self.planned_length, 3),
            'raw_length_m': round(self.raw_length, 3),
            'travelled_m': round(self.travelled, 3),
            'planning_mean_ms': round(sum(times) / len(times), 2) if times else None,
            'planning_max_ms': round(max(times), 2) if times else None,
            'plans': len(times),
            'expanded_cells': self.expanded,
            'replans': self.replans,
            'straight_moves': self.straight_moves,
            'diagonal_moves': self.diagonal_moves,
            'turns': self.turns,
            'duration_s': duration,
            'min_range_m': round(self.min_range, 3) if math.isfinite(self.min_range) else None,
            'max_speed_mps': round(self.max_speed, 3),
            'point_errors_m': [round(e, 3) for e in errors],
            'mean_error_m': round(sum(errors) / len(errors), 3) if errors else None,
            'max_error_m': round(max(errors), 3) if errors else None,
        }
