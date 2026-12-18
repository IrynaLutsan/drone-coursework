"""safety rules based on lidar ranges and data age"""
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class SafetyConfig:
    stop_distance: float = 0.55
    critical_distance: float = 0.35
    sector_half_angle: float = math.radians(35.0)
    data_timeout: float = 2.0


def valid_ranges(ranges, range_min, range_max):
    ranges = np.asarray(ranges, dtype=float)
    return np.isfinite(ranges) & (ranges >= range_min) & (ranges <= range_max)


def minimum_range(ranges, range_min, range_max):
    mask = valid_ranges(ranges, range_min, range_max)
    return float(np.min(np.asarray(ranges, dtype=float)[mask])) if mask.any() else math.inf


def sector_minimum(angles, ranges, heading, half_angle):
    delta = np.abs(np.arctan2(np.sin(angles - heading), np.cos(angles - heading)))
    inside = np.asarray(ranges)[delta <= half_angle]
    return float(inside.min()) if len(inside) else math.inf


def stale_source(ages, timeout):
    for name, age in ages.items():
        if age is None or age > timeout:
            return name
    return ''


def critical_reason(ages, nearest, config):
    lost = stale_source(ages, config.data_timeout)
    if lost:
        return f'data_lost:{lost}'
    if nearest < config.critical_distance:
        return 'critical_distance'
    return ''
