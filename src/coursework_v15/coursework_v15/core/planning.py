from dataclasses import dataclass
import heapq
import itertools
import math
import time
from typing import Protocol, Tuple
from .grid import GridMap, Cell
from .geometry import Point, point_error


@dataclass(frozen=True)
class PlanResult:
    success: bool
    reason: str
    cells: Tuple[Cell,...] = ()
    points: Tuple[Point,...] = ()
    expanded: int = 0
    planning_ms: float = 0.0

    @property
    def horizontal_vertical_transitions(self):
        return sum(abs(a[0]-b[0])+abs(a[1]-b[1]) == 1 for a,b in zip(self.cells,self.cells[1:]))

    @property
    def diagonal_transitions(self):
        return sum(abs(a[0]-b[0]) == 1 and abs(a[1]-b[1]) == 1 for a,b in zip(self.cells,self.cells[1:]))


class Planner(Protocol):
    def plan(self, grid: GridMap, start: Point, goal: Point) -> PlanResult: ...


class AStarPlanner:
    def __init__(self, neighbors=4, heuristic="manhattan", weight=1.0, max_expansions=None):
        if neighbors != 4 or heuristic != "manhattan" or weight != 1.0:
            raise ValueError("algorithm_A_requires_four_neighbors_manhattan_weight_one")
        if max_expansions is not None and max_expansions <= 0:
            raise ValueError("invalid_max_expansions")
        self.max_expansions = max_expansions

    def plan(self, grid: GridMap, start: Point, goal: Point) -> PlanResult:
        began = time.perf_counter()
        def result(success,reason,cells=(),points=(),expanded=0):
            return PlanResult(success,reason,tuple(cells),tuple(points),expanded,(time.perf_counter()-began)*1000)
        try:
            source, target = grid.world_to_cell(start), grid.world_to_cell(goal)
        except (ValueError,OverflowError):
            return result(False,"nonfinite_endpoint")
        for label,cell in (("start",source),("goal",target)):
            if not grid.in_bounds(cell):
                return result(False,label+"_outside_map")
            if not grid.is_free(cell):
                return result(False,label+"_blocked")
        if not grid.segment_free(start,grid.cell_to_world(source)):
            return result(False,"start_connector_blocked")
        if not grid.segment_free(grid.cell_to_world(target),goal):
            return result(False,"goal_connector_blocked")
        seq = itertools.count()
        h = lambda p: abs(p[0]-target[0])+abs(p[1]-target[1])
        heap = [(h(source),next(seq),0.0,source)]
        costs = {source:0.0}; parent = {}; closed = set(); expanded=0
        while heap:
            _,_,g,current = heapq.heappop(heap)
            if current in closed or g > costs[current]:
                continue
            closed.add(current); expanded += 1
            if current == target:
                cells=[current]
                while current != source:
                    current=parent[current]; cells.append(current)
                cells.reverse()
                points = [start]
                points.extend(grid.cell_to_world(c) for c in cells)
                points.append(goal)
                points = [p for i,p in enumerate(points) if i == 0 or point_error(p,points[i-1]) > 1e-12]
                if not grid.path_free(points):
                    return result(False,"invalid_reconstructed_path",expanded=expanded)
                return result(True,"ok",cells,points,expanded)
            if self.max_expansions is not None and expanded >= self.max_expansions:
                return result(False,"expansion_limit",expanded=expanded)
            c,r = current
            for nxt in ((c+1,r),(c-1,r),(c,r+1),(c,r-1)):
                if not grid.is_free(nxt) or nxt in closed:
                    continue
                score=g+grid.cost(nxt)
                if score < costs.get(nxt,math.inf):
                    costs[nxt]=score; parent[nxt]=current
                    heapq.heappush(heap,(score+h(nxt),next(seq),score,nxt))
        return result(False,"no_path",expanded=expanded)


def smooth_path(grid: GridMap, points, mode="converged"):
    if mode not in ("off","once","converged"):
        raise ValueError("invalid_smoothing_mode")
    path=tuple(points)
    if not path or not grid.path_free(path):
        raise ValueError("invalid_input_path")
    if mode == "off":
        return path
    while len(path)>2:
        new=[path[0]]; i=0
        while i<len(path)-1:
            j=len(path)-1
            while j>i+1 and not grid.segment_free(path[i],path[j]):
                j-=1
            new.append(path[j]); i=j
        new=tuple(new)
        if new == path or mode == "once":
            path=new; break
        path=new
    if not grid.path_free(path):
        raise ValueError("invalid_smoothed_path")
    return path


def path_length(points):
    return sum(point_error(a,b) for a,b in zip(points,points[1:]))


def path_turns(points, angle_tolerance=1e-6):
    turns=0
    for a,b,c in zip(points,points[1:],points[2:]):
        u=(b[0]-a[0],b[1]-a[1]); v=(c[0]-b[0],c[1]-b[1])
        if math.hypot(*u)<1e-12 or math.hypot(*v)<1e-12:
            continue
        angle=abs(math.atan2(u[0]*v[1]-u[1]*v[0],u[0]*v[0]+u[1]*v[1]))
        turns += angle>angle_tolerance
    return turns
