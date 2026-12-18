from dataclasses import dataclass
import math
from .geometry import Point, point_error, segment_distance


@dataclass(frozen=True)
class FollowResult:
    vx: float = 0.0
    vy: float = 0.0
    reached: bool = False
    blocked: bool = False
    reason: str = "ok"


class PathFollower:
    def __init__(self, max_speed, goal_tolerance=.2, waypoint_tolerance=.08,
                 braking_accel=.5, accel_limit=.6, cross_track_limit=.15,
                 lookahead_s=.6, turn_speed=.15):
        vals=(max_speed,goal_tolerance,waypoint_tolerance,braking_accel,accel_limit,cross_track_limit,lookahead_s,turn_speed)
        if not all(math.isfinite(v) and v>0 for v in vals):
            raise ValueError("invalid_follower_parameter")
        self.max_speed=max_speed; self.goal_tolerance=goal_tolerance
        self.waypoint_tolerance=waypoint_tolerance; self.braking_accel=braking_accel
        self.accel_limit=accel_limit; self.cross_track_limit=cross_track_limit
        self.lookahead_s=lookahead_s; self.turn_speed=min(turn_speed,max_speed)
        self.path=(); self.index=1; self._velocity=(0.0,0.0)
        self.critical_indices=frozenset(); self.critical_tolerance=.01

    def set_path(self, points, critical_indices=(), critical_tolerance=.01):
        points=tuple(tuple(p) for p in points)
        if not points or any(len(p)!=2 or not all(math.isfinite(v) for v in p) for p in points):
            raise ValueError("invalid_follower_path")
        critical_indices=tuple(critical_indices)
        if (not math.isfinite(critical_tolerance) or critical_tolerance<=0 or
                any(isinstance(i,bool) or not isinstance(i,int) or not 1<=i<len(points)-1 for i in critical_indices)):
            raise ValueError("invalid_critical_waypoint")
        self.critical_indices=frozenset(critical_indices)
        self.critical_tolerance=min(critical_tolerance,self.waypoint_tolerance)
        self.path=points; self.index=min(1,len(points)-1); self._velocity=(0.0,0.0)

    def stop(self):
        self._velocity=(0.0,0.0)
        return FollowResult()

    def remaining_path(self, position):
        if not self.path:
            return ()
        return (tuple(position),)+self.path[self.index:]

    def command(self, position: Point, dt: float, grid):
        if not self.path:
            return FollowResult(blocked=True,reason="no_path")
        if not all(math.isfinite(v) for v in position) or not math.isfinite(dt) or dt<=0:
            self.stop(); return FollowResult(blocked=True,reason="invalid_control_input")
        if point_error(position,self.path[-1])<=self.goal_tolerance+1e-12:
            self.stop(); return FollowResult(reached=True,reason="goal_reached")
        if not grid.path_free(self.remaining_path(position)):
            self.stop(); return FollowResult(blocked=True,reason="path_blocked")
        while self.index<len(self.path)-1 and point_error(position,self.path[self.index])<=(
                self.critical_tolerance if self.index in self.critical_indices else self.waypoint_tolerance):
            self.index+=1
        previous=self.path[max(0,self.index-1)]; target=self.path[self.index]
        if segment_distance(position,previous,target)>self.cross_track_limit:
            self.stop(); return FollowResult(blocked=True,reason="cross_track_limit")
        dx,dy=target[0]-position[0],target[1]-position[1]; distance=math.hypot(dx,dy)
        if distance<1e-12:
            self.stop(); return FollowResult(blocked=True,reason="degenerate_segment")
        last=self.index==len(self.path)-1
        stop_distance=max(0,distance-(self.goal_tolerance if last else 0))
        speed=min(self.max_speed, math.sqrt(2*self.braking_accel*stop_distance),1.2*distance)
        if not last:
            nxt=self.path[self.index+1]
            ux,uy=dx/distance,dy/distance
            nx,ny=nxt[0]-target[0],nxt[1]-target[1]; norm=math.hypot(nx,ny)
            turn=abs(math.atan2(ux*ny-uy*nx,ux*nx+uy*ny)) if norm>1e-12 else math.pi
            corner_speed=self.turn_speed+(self.max_speed-self.turn_speed)*max(0,math.cos(turn/2))**4
            speed=min(speed,math.sqrt(corner_speed**2+2*self.braking_accel*distance))
        desired=(speed*dx/distance,speed*dy/distance)
        vx,vy=self._velocity
        change=math.hypot(desired[0]-vx,desired[1]-vy)
        limit=self.accel_limit*min(dt,.5)
        if change>limit:
            ratio=limit/change; desired=(vx+(desired[0]-vx)*ratio,vy+(desired[1]-vy)*ratio)
        probe=(position[0]+desired[0]*self.lookahead_s,position[1]+desired[1]*self.lookahead_s)
        if not grid.segment_free(position,probe):
            self.stop(); return FollowResult(blocked=True,reason="unsafe_control_projection")
        self._velocity=desired
        return FollowResult(*desired)

