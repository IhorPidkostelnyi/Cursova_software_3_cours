from collections import deque
import math
import random
import pytest
from coursework_v15.core.grid import GridMap
from coursework_v15.core.planning import AStarPlanner,smooth_path,path_length,path_turns
from coursework_v15.core.following import PathFollower


def make_grid(obstacles=(),w=20,h=20,res=.2,**kwargs):
    data=[0]*(w*h)
    for c,r in obstacles:data[r*w+c]=100
    return GridMap(w,h,res,data,**kwargs)


def test_astar_four_neighbor_optimal_open_grid_and_raw_metrics():
    g=make_grid();p=AStarPlanner().plan(g,(.3,.3),(3.5,2.1))
    assert p.success and p.reason=="ok"
    start,end=g.world_to_cell((.3,.3)),g.world_to_cell((3.5,2.1))
    assert len(p.cells)-1==abs(start[0]-end[0])+abs(start[1]-end[1])
    assert p.horizontal_vertical_transitions==len(p.cells)-1
    assert p.diagonal_transitions==0
    assert p.expanded>0 and p.planning_ms>=0
    assert p.points[0]==(.3,.3) and p.points[-1]==(3.5,2.1)
    assert g.path_free(p.points)


@pytest.mark.parametrize("args",[{"neighbors":8},{"heuristic":"euclidean"},{"weight":1.5},{"max_expansions":0}])
def test_wrong_variant_algorithm_rejected(args):
    with pytest.raises(ValueError):AStarPlanner(**args)


@pytest.mark.parametrize("start,goal,reason",[
    ((-.1,1),(2,2),"start_outside_map"),((1,1),(5,2),"goal_outside_map"),
    ((math.nan,1),(2,2),"nonfinite_endpoint"),((1,1),(math.inf,2),"nonfinite_endpoint"),
    ((.5,.5),(2.5,2.5),"start_blocked"),((1.5,1.5),(.5,.5),"goal_blocked"),
])
def test_invalid_endpoints_return_failure_without_fake_path(start,goal,reason):
    p=AStarPlanner().plan(make_grid([(2,2)]),start,goal)
    assert not p.success and p.reason==reason and not p.points


def test_map_edge_connector_rejected_even_when_floor_cell_is_free():
    g=make_grid()
    assert AStarPlanner().plan(g,(0,1),(2,2)).reason=="start_connector_blocked"
    assert AStarPlanner().plan(g,(1,1),(0,2)).reason=="goal_connector_blocked"


def test_unreachable_goal_and_expansion_budget():
    g=make_grid([(10,r) for r in range(20)])
    p=AStarPlanner().plan(g,(.3,.3),(3.5,3.5))
    assert not p.success and p.reason=="no_path" and p.expanded>0
    limited=AStarPlanner(max_expansions=1).plan(make_grid(),(.3,.3),(3.5,3.5))
    assert not limited.success and limited.reason=="expansion_limit"


def test_same_cell_path_preserves_exact_continuous_endpoints():
    g=make_grid();p=AStarPlanner().plan(g,(.31,.32),(.38,.36))
    assert p.success and len(p.cells)==1 and p.diagonal_transitions==0
    assert smooth_path(g,p.points)==((.31,.32),(.38,.36))


def test_astar_optimality_against_independent_breadth_first_oracle():
    rng=random.Random(12015)
    for trial in range(30):
        blocked={(c,r) for c in range(12) for r in range(12) if rng.random()<.2}-{(0,0),(11,11)}
        g=make_grid(blocked,12,12,1)
        queue=deque([((0,0),0)]);seen={(0,0)};expected=None
        while queue:
            (c,r),dist=queue.popleft()
            if (c,r)==(11,11):expected=dist;break
            for n in ((c+1,r),(c-1,r),(c,r+1),(c,r-1)):
                if g.is_free(n) and n not in seen:seen.add(n);queue.append((n,dist+1))
        p=AStarPlanner().plan(g,(.5,.5),(11.5,11.5))
        assert p.success==(expected is not None)
        if p.success:
            assert len(p.cells)-1==expected and p.diagonal_transitions==0


def test_penalized_unknown_planner_prefers_longer_known_detour():
    data=[0]*35
    for c in (1,2,3,4,5):data[2*7+c]=-1
    g=GridMap(7,5,1,data,unknown_policy="penalized",unknown_cost=10)
    p=AStarPlanner().plan(g,(.5,2.5),(6.5,2.5))
    assert p.success and len(p.cells)-1==8
    assert all(g.value(c)!=-1 for c in p.cells)


def test_smoothing_reaches_fixed_point_and_never_cuts_obstacle():
    g=make_grid([(10,r) for r in range(2,17)])
    p=AStarPlanner().plan(g,(.5,1.5),(3.5,1.5))
    smooth=smooth_path(g,p.points)
    assert len(smooth)>2 and len(smooth)<len(p.points)
    assert smooth[0]==p.points[0] and smooth[-1]==p.points[-1]
    assert g.path_free(smooth)
    assert smooth_path(g,smooth)==smooth
    assert path_length(smooth)<=path_length(p.points)+1e-9
    assert path_turns(smooth)>0
    assert smooth_path(g,p.points,"off")==p.points
    assert g.path_free(smooth_path(g,p.points,"once"))


def test_smoothing_preserves_clearance_on_inflated_grid():
    g=make_grid([(10,10)],w=25,h=25,res=.1).inflated(.3)
    p=AStarPlanner().plan(g,(.45,.55),(1.85,1.55))
    assert p.success
    smooth=smooth_path(g,p.points)
    assert g.path_free(smooth) and len(smooth)>=3


@pytest.mark.parametrize("path,mode",[([],"converged"),([(-1,1),(1,1)],"converged"),([(.5,.5)],"magic")])
def test_invalid_smoothing_input_rejected(path,mode):
    with pytest.raises(ValueError):smooth_path(make_grid(),path,mode)


def test_path_metrics_handle_zero_length_collinear_and_turnback():
    assert path_length([])==0
    assert path_turns([(0,0),(0,0),(1,0)])==0
    assert path_turns([(0,0),(1,0),(2,0)])==0
    assert path_turns([(0,0),(1,0),(1,1)])==1
    assert path_turns([(0,0),(1,0),(0,0)])==1


def test_follower_stops_at_goal_including_tolerance_boundary():
    f=PathFollower(.7);f.set_path(((.5,.5),(2.5,.5)))
    r=f.command((2.3,.5),.1,make_grid())
    assert r.reached and r.vx==0 and r.vy==0
    assert f.stop().vx==0


def test_follower_bounded_acceleration_and_speed_and_goal_braking():
    g=make_grid(w=80,h=20,res=.1);f=PathFollower(.7)
    f.set_path(((.5,.5),(7.5,.5)))
    first=f.command((.5,.5),.1,g)
    assert 0<math.hypot(first.vx,first.vy)<=.06+1e-10
    for _ in range(30):r=f.command((.5,.5),.1,g)
    assert math.hypot(r.vx,r.vy)==pytest.approx(.7)
    f.set_path(((7.,.5),(7.5,.5)))
    for _ in range(30):near=f.command((7.25,.5),.1,g)
    assert 0<near.vx<.7


def test_follower_responds_to_changed_map_and_excess_cross_track():
    f=PathFollower(.7);f.set_path(((.5,.5),(3.5,.5)))
    blocked=f.command((.5,.5),.1,make_grid([(10,2)]))
    assert blocked.blocked and blocked.reason=="path_blocked" and blocked.vx==0
    offtrack=f.command((.5,.8),.1,make_grid())
    assert offtrack.blocked and offtrack.reason=="cross_track_limit"


def test_follower_turning_does_not_skip_vertex_and_checks_projection():
    f=PathFollower(.7);f.set_path(((.5,.5),(2.5,.5),(2.5,2.5)))
    assert f.command((2.4,.5),.1,make_grid()).vx>0 and f.index==1
    r=f.command((2.49,.5),.1,make_grid())
    assert r.vy>0 and f.index==2
    assert f.remaining_path((2.49,.5))[0]==(2.49,.5)


def test_follower_control_projection_stops_before_wall_beyond_short_waypoint():
    g=make_grid([(8,r) for r in range(20)],w=20,h=20,res=.1)
    f=PathFollower(.7,lookahead_s=2)
    f.set_path(((.5,.5),(.75,.5),(.75,1.5)))
    r=f.command((.5,.5),.5,g)
    assert r.blocked and r.reason=="unsafe_control_projection"


@pytest.mark.parametrize("args",[{"max_speed":0},{"max_speed":math.nan},{"max_speed":.7,"turn_speed":0}])
def test_follower_config_validation(args):
    with pytest.raises(ValueError):PathFollower(**args)


def test_follower_empty_bad_path_and_control_input():
    f=PathFollower(.7)
    assert f.command((.5,.5),.1,make_grid()).reason=="no_path"
    assert f.remaining_path((.5,.5))==()
    for points in ([],[(math.inf,1)],[(1,2,3)]):
        with pytest.raises(ValueError):f.set_path(points)
    f.set_path(((.5,.5),(2.5,.5)))
    assert f.command((.5,.5),0,make_grid()).reason=="invalid_control_input"
    assert f.command((math.nan,.5),.1,make_grid()).reason=="invalid_control_input"


def test_critical_recovery_entry_closer_than_normal_tolerance_is_not_skipped():
    path=((.5,.5),(.561,.5),(.561,1.5));g=make_grid()
    f=PathFollower(.7,waypoint_tolerance=.08)
    f.set_path(path,critical_indices=(1,),critical_tolerance=.01)
    first=f.command((.5,.5),.1,g)
    assert f.index==1 and first.vx>0 and first.vy==0
    near=f.command((.556,.5),.1,g)
    assert f.index==2 and near.vy>0
    f.set_path(path)
    normal=f.command((.5,.5),.1,g)
    assert not f.critical_indices and f.index==2 and normal.vy>0


@pytest.mark.parametrize("indices,tolerance",[((0,),.01),((3,),.01),((1.5,),.01),((True,),.01),
    ((1,),0),((1,),math.nan),((1,),math.inf)])
def test_critical_waypoint_indices_and_tolerance_are_validated(indices,tolerance):
    f=PathFollower(.7)
    with pytest.raises(ValueError):f.set_path(((.5,.5),(1.5,.5),(1.5,1.5)),indices,tolerance)
