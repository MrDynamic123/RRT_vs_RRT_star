"""Transforms logical browser coordinates to a right-handed world frame."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class CoordinateTransform:
    height: float
    scale: float = 0.01

    def __post_init__(self):
        if (
            not math.isfinite(self.height)
            or self.height <= 0
            or not math.isfinite(self.scale)
            or self.scale <= 0
        ):
            raise ValueError("Map height and scale must be positive")

    def forward(self, point):
        return [point[0] * self.scale, (self.height - point[1]) * self.scale]

    def inverse(self, point):
        return [point[0] / self.scale, self.height - point[1] / self.scale]
