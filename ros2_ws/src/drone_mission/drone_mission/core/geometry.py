"""plane geometry and path measures"""
import math


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def path_length(points):
    return sum(distance(a, b) for a, b in zip(points, points[1:]))


def count_turns(points, min_angle=math.radians(1.0)):
    turns = 0
    for a, b, c in zip(points, points[1:], points[2:]):
        first = math.atan2(b[1] - a[1], b[0] - a[0])
        second = math.atan2(c[1] - b[1], c[0] - b[0])
        delta = abs(math.atan2(math.sin(second - first), math.cos(second - first)))
        turns += delta > min_angle
    return turns


def count_moves(cells):
    diagonal = sum(a[0] != b[0] and a[1] != b[1] for a, b in zip(cells, cells[1:]))
    return max(0, len(cells) - 1) - diagonal, diagonal


def rotate_by_quaternion(points, quaternion):
    import numpy as np
    vector = np.asarray(quaternion[:3], dtype=float)
    cross = 2.0 * np.cross(vector, points)
    return points + quaternion[3] * cross + np.cross(vector, cross)
