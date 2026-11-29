"""Pure geometry shared by the controller's safety and metrics checks."""

import math


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def segment_distance(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    length = dx * dx + dy * dy
    t = (
        0
        if length == 0
        else max(
            0,
            min(1, ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length),
        )
    )
    return math.hypot(point[0] - start[0] - t * dx, point[1] - start[1] - t * dy)
