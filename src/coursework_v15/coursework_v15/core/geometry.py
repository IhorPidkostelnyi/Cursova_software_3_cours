from dataclasses import dataclass
import math
from typing import Iterable, Tuple

Point = Tuple[float, float]


@dataclass(frozen=True)
class SE2:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (self.x, self.y, self.yaw)):
            raise ValueError("nonfinite_transform")

    def vector(self, p: Point) -> Point:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return c*p[0]-s*p[1], s*p[0]+c*p[1]

    def point(self, p: Point) -> Point:
        x, y = self.vector(p)
        return x+self.x, y+self.y

    def inverse(self):
        inv = SE2(0, 0, -self.yaw)
        x, y = inv.vector((-self.x, -self.y))
        return SE2(x, y, -self.yaw)

    def compose(self, other):
        x, y = self.point((other.x, other.y))
        return SE2(x, y, self.yaw+other.yaw)


def point_error(actual: Point, target: Point) -> float:
    return math.hypot(actual[0]-target[0], actual[1]-target[1])


def reached(actual: Point, target: Point, tolerance: float) -> bool:
    if not math.isfinite(tolerance) or tolerance < 0:
        raise ValueError("invalid_tolerance")
    return point_error(actual, target) <= tolerance+1e-12


def targets_from_offsets(start: Point, offsets: Iterable[Point]):
    offsets=tuple(offsets)
    if not all(math.isfinite(v) for p in (start,*offsets) for v in p):
        raise ValueError("nonfinite_route")
    return tuple((start[0]-dx, start[1]-dy) for dx, dy in offsets)


def segment_distance(p: Point, a: Point, b: Point) -> float:
    dx, dy = b[0]-a[0], b[1]-a[1]
    norm = dx*dx+dy*dy
    if norm == 0:
        return point_error(p, a)
    t = max(0.0, min(1.0, ((p[0]-a[0])*dx+(p[1]-a[1])*dy)/norm))
    return point_error(p, (a[0]+t*dx, a[1]+t*dy))

