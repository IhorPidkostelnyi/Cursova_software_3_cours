from dataclasses import dataclass
import math
from typing import Sequence, Tuple
from .geometry import SE2, Point

Cell = Tuple[int, int]


@dataclass(frozen=True)
class GridMap:
    width: int
    height: int
    resolution: float
    data: Sequence[int]
    origin_x: float = 0.0
    origin_y: float = 0.0
    origin_yaw: float = 0.0
    occupied_threshold: int = 65
    unknown_policy: str = "blocked"
    unknown_cost: float = 3.0

    def __post_init__(self):
        if (isinstance(self.width, bool) or isinstance(self.height, bool)
                or not isinstance(self.width, int) or not isinstance(self.height, int)
                or self.width <= 0 or self.height <= 0):
            raise ValueError("invalid_grid_shape")
        if not math.isfinite(self.resolution) or self.resolution <= 0:
            raise ValueError("invalid_resolution")
        if len(self.data) != self.width*self.height:
            raise ValueError("grid_data_length")
        if any(v < -1 or v > 100 for v in self.data):
            raise ValueError("invalid_occupancy")
        if not 1 <= self.occupied_threshold <= 100:
            raise ValueError("invalid_occupied_threshold")
        if self.unknown_policy not in ("blocked", "penalized", "free"):
            raise ValueError("invalid_unknown_policy")
        if not math.isfinite(self.unknown_cost) or self.unknown_cost < 1:
            raise ValueError("invalid_unknown_cost")
        object.__setattr__(self, "data", tuple(self.data))
        object.__setattr__(self, "_transform", SE2(self.origin_x, self.origin_y, self.origin_yaw))

    def in_bounds(self, cell: Cell) -> bool:
        return 0 <= cell[0] < self.width and 0 <= cell[1] < self.height

    def world_to_local(self, p: Point) -> Point:
        if not all(math.isfinite(v) for v in p):
            raise ValueError("nonfinite_point")
        return self._transform.inverse().point(p)

    def world_to_cell(self, p: Point) -> Cell:
        x, y = self.world_to_local(p)
        return math.floor(x/self.resolution), math.floor(y/self.resolution)

    def cell_to_world(self, cell: Cell) -> Point:
        if not self.in_bounds(cell):
            raise ValueError("cell_outside_map")
        return self._transform.point(((cell[0]+.5)*self.resolution,
                                      (cell[1]+.5)*self.resolution))

    def value(self, cell: Cell) -> int:
        if not self.in_bounds(cell):
            raise ValueError("cell_outside_map")
        return self.data[cell[1]*self.width+cell[0]]

    def is_free(self, cell: Cell) -> bool:
        if not self.in_bounds(cell):
            return False
        value = self.value(cell)
        return value < self.occupied_threshold and (value != -1 or self.unknown_policy != "blocked")

    def cost(self, cell: Cell) -> float:
        if not self.is_free(cell):
            return math.inf
        return self.unknown_cost if self.value(cell) == -1 and self.unknown_policy == "penalized" else 1.0

    def inflated(self, clearance_m: float):
        if not math.isfinite(clearance_m) or clearance_m < 0:
            raise ValueError("invalid_clearance")
        if clearance_m == 0:
            return self
        cells = list(self.data)
        steps = math.ceil(clearance_m/self.resolution)+1
        radius=(clearance_m-1e-12)/self.resolution
        footprint=[]
        for dr in range(-steps,steps+1):
            gap_y=max(abs(dr)-1,0)
            if gap_y<radius:
                footprint.append((dr,math.ceil(math.sqrt(radius*radius-gap_y*gap_y))))
        for r in range(self.height):
            first=None
            for c in range(self.width+1):
                value=self.data[r*self.width+c] if c<self.width else 0
                blocked=c<self.width and (value>=self.occupied_threshold or (value==-1 and self.unknown_policy=="blocked"))
                if blocked and first is None:
                    first=c
                elif not blocked and first is not None:
                    for dr,dc in footprint:
                        row=r+dr
                        if 0<=row<self.height:
                            left=max(0,first-dc);right=min(self.width,c+dc)
                            cells[row*self.width+left:row*self.width+right]=[100]*(right-left)
                    first=None
        padding=max(0,math.ceil(radius))
        for r in range(self.height):
            if r<padding or self.height-r-1<padding:
                cells[r*self.width:(r+1)*self.width]=[100]*self.width
            else:
                size=min(padding,self.width)
                cells[r*self.width:r*self.width+size]=[100]*size
                cells[(r+1)*self.width-size:(r+1)*self.width]=[100]*size
        return GridMap(self.width,self.height,self.resolution,cells,self.origin_x,self.origin_y,
                       self.origin_yaw,self.occupied_threshold,self.unknown_policy,self.unknown_cost)

    def segment_cells(self, a: Point, b: Point):
        ax, ay = self.world_to_local(a); bx, by = self.world_to_local(b)
        ax /= self.resolution; ay /= self.resolution
        bx /= self.resolution; by /= self.resolution
        dx, dy = bx-ax, by-ay
        events = {0.0,1.0}
        for u, v in ((ax,bx),(ay,by)):
            if abs(v-u) > 1e-14:
                for line in range(math.floor(min(u,v))+1,math.ceil(max(u,v))):
                    t = (line-u)/(v-u)
                    if 0 < t < 1:
                        events.add(t)
        times = sorted(events)
        samples = times + [(u+v)/2 for u,v in zip(times,times[1:])]
        result = set()
        for t in samples:
            x,y = ax+t*dx, ay+t*dy
            cs,rs = {math.floor(x)},{math.floor(y)}
            if abs(x-round(x)) < 1e-10:
                cs.update((round(x)-1,round(x)))
            if abs(y-round(y)) < 1e-10:
                rs.update((round(y)-1,round(y)))
            result.update((c,r) for c in cs for r in rs)
        return result

    def segment_free(self, a: Point, b: Point) -> bool:
        try:
            return all(self.is_free(cell) for cell in self.segment_cells(a,b))
        except (ValueError, OverflowError):
            return False

    def path_free(self, points) -> bool:
        points = tuple(points)
        if not points:
            return False
        if len(points) == 1:
            return self.segment_free(points[0],points[0])
        return all(self.segment_free(a,b) for a,b in zip(points,points[1:]))

