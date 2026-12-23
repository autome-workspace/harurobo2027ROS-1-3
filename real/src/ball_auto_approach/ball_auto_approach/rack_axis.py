"""Two-point calibration of one MAS-CAN 24-bit position channel."""
from dataclasses import dataclass
from math import isfinite


def delta(raw, zero):
    return ((raw-zero + (1 << 23)) % (1 << 24)) - (1 << 23)


@dataclass(frozen=True)
class Axis:
    zero: int
    end: int
    stroke: float
    direction: int
    speed: int

    def __post_init__(self):
        if (not all(type(v) is int and 0 <= v < 1 << 24 for v in (self.zero, self.end))
                or not 0 < abs(delta(self.end, self.zero)) < 1 << 23
                or not isinstance(self.stroke, (int, float)) or not .008 < self.stroke < 2.
                or self.direction not in (-1, 1)
                or type(self.speed) is not int or not 1 <= self.speed <= 10):
            raise ValueError('Missing or invalid rack calibration')

    def position(self, raw):
        return self.stroke * delta(raw, self.zero) / delta(self.end, self.zero)

    def command(self, actual, goal):
        if not (isfinite(actual) and -.004 <= actual <= self.stroke+.004
                and 0 <= goal <= self.stroke):
            raise ValueError('Rack position or target outside calibrated travel')
        error = goal-actual
        if abs(error) <= .003:
            return 0
        return self.direction * (self.speed if error > 0 else -self.speed)
