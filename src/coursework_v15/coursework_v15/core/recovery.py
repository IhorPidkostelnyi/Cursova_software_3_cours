from collections import deque
from dataclasses import dataclass
import math
import time
from typing import Optional, Tuple
from .geometry import Point, point_error
from .planning import PlanResult, path_length, smooth_path


@dataclass(frozen=True)
class RecoveryResult:
    plan: PlanResult
    points: Tuple[Point,...] = ()
    connector_points: Tuple[Point,...] = ()
    connector_length_m: float = 0.0
    recovered: bool = False
    entry_point: Optional[Point] = None
    entry_search_expanded: int = 0
    candidates_checked: int = 0

    @property
    def entry_index(self):
        return len(self.connector_points)-1 if self.recovered else 0

    @property
    def metadata(self):
        return {"recovered":self.recovered,"connector_length_m":self.connector_length_m,
                "connector_points_m":[list(p) for p in self.connector_points],
                "entry_point_m":list(self.entry_point) if self.entry_point is not None else None,
                "entry_index":self.entry_index,
                "entry_search_expanded":self.entry_search_expanded,"candidates_checked":self.candidates_checked,
                "astar_expanded":self.plan.expanded,
                "policy":"Only the bounded connector uses base clearance; nominal suffix retains control reserve. Both grid paths use the configured planner; BFS only enumerates candidate entries."}


def _deduplicate(points):
    result=[]
    for point in points:
        if not result or point_error(result[-1],point)>1e-12:result.append(point)
    return tuple(result)


def plan_with_recovery(planner,reserved,safety,start,goal,max_connector_m=.3,
                       smoothing="converged",max_search_cells=10000,max_candidates=128):
    began=time.perf_counter();expanded=0;searched=0;candidates=0;nominal_attempted=False
    if not math.isfinite(max_connector_m) or max_connector_m<0:
        raise ValueError("invalid_recovery_distance")
    if not isinstance(max_search_cells,int) or max_search_cells<=0 or not isinstance(max_candidates,int) or max_candidates<=0:
        raise ValueError("invalid_recovery_search_limit")
    attributes=("width","height","resolution","origin_x","origin_y","origin_yaw")
    if any(getattr(reserved,key)!=getattr(safety,key) for key in attributes):
        raise ValueError("incompatible_recovery_grid_geometry")

    def failed(reason):
        return RecoveryResult(PlanResult(False,reason,expanded=expanded,planning_ms=(time.perf_counter()-began)*1000),
                              entry_search_expanded=searched,candidates_checked=candidates)

    try:
        source=reserved.world_to_cell(start);target=reserved.world_to_cell(goal)
    except (ValueError,OverflowError):return failed("nonfinite_endpoint")
    if not safety.in_bounds(source):return failed("start_outside_map")
    if not reserved.in_bounds(target):return failed("goal_outside_map")
    if not safety.segment_free(start,start):return failed("start_safety_blocked")
    if not reserved.segment_free(goal,goal):return failed("goal_reserved_blocked")

    if reserved.segment_free(start,start):
        plan=planner.plan(reserved,start,goal);expanded+=plan.expanded
        if not plan.success:return failed(plan.reason)
        points=smooth_path(reserved,plan.points,smoothing)
        if not safety.path_free(points):return failed("nominal_path_not_safe")
        final=PlanResult(True,plan.reason,plan.cells,plan.points,expanded,(time.perf_counter()-began)*1000)
        return RecoveryResult(final,points)
    if max_connector_m==0:return failed("recovery_disabled")

    queue=deque([(source,0)]);seen={source}
    max_steps=math.floor(max_connector_m/safety.resolution)+1
    while queue:
        cell,steps=queue.popleft();searched+=1
        if searched>max_search_cells:return failed("recovery_search_limit")
        entry=safety.cell_to_world(cell)
        if (cell!=source and reserved.is_free(cell)
                and point_error(start,entry)<=max_connector_m+1e-12):
            if candidates>=max_candidates:return failed("recovery_candidate_limit")
            candidates+=1
            connector=planner.plan(safety,start,entry);expanded+=connector.expanded
            if connector.success and path_length(connector.points)<=max_connector_m+1e-12:
                nominal_attempted=True
                nominal=planner.plan(reserved,entry,goal);expanded+=nominal.expanded
                if nominal.success:
                    connector_points=smooth_path(safety,connector.points,smoothing)
                    nominal_points=smooth_path(reserved,nominal.points,smoothing)
                    points=_deduplicate(connector_points+nominal_points)
                    if (path_length(connector_points)<=max_connector_m+1e-12 and
                            safety.path_free(points) and reserved.path_free(nominal_points)):
                        cells=connector.cells+nominal.cells[1:]
                        raw_points=_deduplicate(connector.points+nominal.points)
                        result=PlanResult(True,"ok_recovery",cells,raw_points,expanded,(time.perf_counter()-began)*1000)
                        return RecoveryResult(result,points,connector_points,path_length(connector_points),True,
                                              entry,searched,candidates)
        if steps<max_steps:
            c,r=cell
            for nxt in ((c+1,r),(c-1,r),(c,r+1),(c,r-1)):
                if nxt not in seen and safety.is_free(nxt):
                    seen.add(nxt);queue.append((nxt,steps+1))
    return failed("recovery_no_route_from_entries" if nominal_attempted else
                  "recovery_no_valid_connector" if candidates else "recovery_no_entry_within_limit")
