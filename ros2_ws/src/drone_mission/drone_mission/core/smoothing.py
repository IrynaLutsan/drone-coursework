"""path shortening with collision checks"""
from .grid_map import segment_is_free

MAX_ITERATIONS = {'none': 0, 'once': 1, 'until_stable': None}


def remove_collinear(cells):
    if len(cells) < 3:
        return list(cells)
    result = [cells[0]]
    for previous, current, following in zip(cells, cells[1:], cells[2:]):
        before = (current[0] - previous[0], current[1] - previous[1])
        after = (following[0] - current[0], following[1] - current[1])
        if before[0] * after[1] != before[1] * after[0]:
            result.append(current)
    result.append(cells[-1])
    return result


def shortcut_pass(cells, forbidden):
    result = [cells[0]]
    for index in range(1, len(cells) - 1):
        if not segment_is_free(forbidden, result[-1], cells[index + 1]):
            result.append(cells[index])
    result.append(cells[-1])
    return result


def smooth(cells, forbidden, mode='until_stable'):
    if mode not in MAX_ITERATIONS:
        raise ValueError(f'Невідомий режим згладжування: {mode}')
    current = remove_collinear(cells)
    limit = MAX_ITERATIONS[mode]
    passes = 0
    while len(current) > 2 and (limit is None or passes < limit):
        candidate = shortcut_pass(current, forbidden)
        passes += 1
        if candidate == current:
            break
        current = candidate
    return current, passes
