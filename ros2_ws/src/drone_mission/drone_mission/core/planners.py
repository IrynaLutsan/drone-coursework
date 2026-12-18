"""grid search algorithms, registered by name in PLANNERS"""
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
import heapq
import math

SQRT2 = math.sqrt(2.0)
STRAIGHT_MOVES = ((0, 1, 1.0), (1, 0, 1.0), (0, -1, 1.0), (-1, 0, 1.0))
DIAGONAL_MOVES = ((1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2))


def manhattan(d_row, d_col):
    return d_row + d_col


def octile(d_row, d_col):
    return max(d_row, d_col) + (SQRT2 - 1.0) * min(d_row, d_col)


def euclidean(d_row, d_col):
    return math.hypot(d_row, d_col)


def zero(_d_row, _d_col):
    return 0.0


HEURISTICS = {'manhattan': manhattan, 'octile': octile,
              'euclidean': euclidean, 'zero': zero}


@dataclass(frozen=True)
class SearchResult:
    cells: list = field(default_factory=list)
    expanded: int = 0
    cost: float = math.inf

    @property
    def found(self):
        return bool(self.cells)


class GridPlanner(ABC):
    @abstractmethod
    def plan(self, blocked, unknown, start, goal):
        pass


class AStarPlanner(GridPlanner):
    def __init__(self, heuristic='manhattan', connectivity=4, weight=1.0,
                 unknown_cost=3.0):
        if heuristic not in HEURISTICS:
            raise ValueError(f'Невідома евристика: {heuristic}')
        if connectivity not in (4, 8):
            raise ValueError('Кількість сусідів має бути 4 або 8')
        if connectivity == 8 and heuristic == 'manhattan':
            raise ValueError('Манхеттенська евристика недопустима для 8 сусідів')
        if unknown_cost < 1.0:
            raise ValueError('Вартість невідомої клітини має бути не менша за 1')
        self._heuristic = HEURISTICS[heuristic]
        self._moves = STRAIGHT_MOVES + (DIAGONAL_MOVES if connectivity == 8 else ())
        self._weight = weight
        self._unknown_cost = unknown_cost

    def plan(self, blocked, unknown, start, goal):
        rows, cols = blocked.shape
        for row, col in (start, goal):
            if not (0 <= row < rows and 0 <= col < cols) or blocked[row, col]:
                return SearchResult()

        def estimate(row, col):
            return self._weight * self._heuristic(abs(goal[0] - row),
                                                  abs(goal[1] - col))

        cost = {start: 0.0}
        parent = {start: None}
        closed = set()
        h_start = estimate(*start)
        # with equal f the cell closer to the goal goes first
        queue = [(h_start, h_start, start)]
        while queue:
            _, _, current = heapq.heappop(queue)
            if current in closed:
                continue
            closed.add(current)
            if current == goal:
                return SearchResult(self._restore(parent, goal), len(closed),
                                    cost[goal])
            row, col = current
            for d_row, d_col, step in self._moves:
                n_row, n_col = row + d_row, col + d_col
                if not (0 <= n_row < rows and 0 <= n_col < cols):
                    continue
                neighbour = (n_row, n_col)
                if neighbour in closed or blocked[n_row, n_col]:
                    continue
                # do not cut obstacle corners
                if d_row and d_col and (blocked[row, n_col] or blocked[n_row, col]):
                    continue
                factor = self._unknown_cost if unknown[n_row, n_col] else 1.0
                candidate = cost[current] + step * factor
                if candidate < cost.get(neighbour, math.inf):
                    cost[neighbour] = candidate
                    parent[neighbour] = current
                    h_value = estimate(n_row, n_col)
                    heapq.heappush(queue, (candidate + h_value, h_value, neighbour))
        return SearchResult(expanded=len(closed))

    @staticmethod
    def _restore(parent, goal):
        cells = [goal]
        while parent[cells[-1]] is not None:
            cells.append(parent[cells[-1]])
        return cells[::-1]


PLANNERS = {'astar': AStarPlanner}


def create_planner(name, **options):
    if name not in PLANNERS:
        raise ValueError(f'Невідомий алгоритм планування: {name}')
    return PLANNERS[name](**options)
