"""mission route as offsets from the start point"""
from dataclasses import dataclass

MIN_POINTS = 4


@dataclass(frozen=True)
class Route:
    offsets: tuple
    offset_sign: int = 1

    def __post_init__(self):
        if len(self.offsets) < MIN_POINTS:
            raise ValueError(f'Маршрут має містити щонайменше {MIN_POINTS} точки')
        if self.offset_sign not in (1, -1):
            raise ValueError('offset_sign має бути 1 або -1')

    @classmethod
    def from_flat(cls, values, offset_sign=1):
        if len(values) % 2:
            raise ValueError('Непарна кількість координат маршруту')
        pairs = tuple((float(x), float(y)) for x, y in zip(values[::2], values[1::2]))
        return cls(pairs, offset_sign)

    def targets(self, start):
        return [(start[0] + self.offset_sign * dx, start[1] + self.offset_sign * dy)
                for dx, dy in self.offsets]
