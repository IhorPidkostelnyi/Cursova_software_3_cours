import gzip
import hashlib
import json
import math
from pathlib import Path
import pytest
from coursework_v15.core.geometry import SE2
from coursework_v15.core.grid import GridMap
from coursework_v15.core.planning import AStarPlanner,path_length
from coursework_v15.core.recovery import plan_with_recovery


def maps(w=12,h=10,blocked_columns=(4,5),safety_obstacles=()):
    safety=[0]*(w*h);reserved=[0]*(w*h)
    for c in blocked_columns:
        for r in range(h):reserved[r*w+c]=100
    for c,r in safety_obstacles:safety[r*w+c]=100
    return GridMap(w,h,1,reserved),GridMap(w,h,1,safety)


def assert_proof(result,reserved,safety,limit):
    assert result.plan.success
    assert safety.path_free(result.points)
    assert result.plan.diagonal_transitions==0
    assert all(abs(a[0]-b[0])+abs(a[1]-b[1])==1 for a,b in zip(result.plan.cells,result.plan.cells[1:]))
    if result.recovered:
        assert safety.path_free(result.connector_points)
        assert reserved.path_free(result.points[result.entry_index:])
        assert result.points[result.entry_index]==result.entry_point
        assert result.connector_length_m<=limit+1e-12
        assert result.connector_length_m==pytest.approx(path_length(result.connector_points))
    else:assert reserved.path_free(result.points)


def test_normal_path_retains_reserve_and_does_not_invent_recovery():
    reserved,safety=maps(blocked_columns=())
    r=plan_with_recovery(AStarPlanner(),reserved,safety,(1.5,1.5),(8.5,6.5))
    assert_proof(r,reserved,safety,.3)
    assert not r.recovered and r.entry_index==0 and r.entry_point is None
    assert r.candidates_checked==r.entry_search_expanded==0


def test_short_connector_and_nominal_suffix_keep_four_connected_raw_plan():
    reserved,safety=maps()
    before=(reserved.data,safety.data)
    r=plan_with_recovery(AStarPlanner(),reserved,safety,(5.5,4.5),(9.5,7.5),max_connector_m=1.1)
    assert r.recovered and r.entry_point==(6.5,4.5)
    assert_proof(r,reserved,safety,1.1)
    assert r.plan.points[0]==(5.5,4.5) and r.plan.points[-1]==(9.5,7.5)
    assert r.plan.horizontal_vertical_transitions==len(r.plan.cells)-1
    assert r.metadata["entry_index"]==r.entry_index
    assert (reserved.data,safety.data)==before


def test_first_nominal_entry_in_disconnected_component_does_not_cause_false_failure():
    reserved,safety=maps()
    r=plan_with_recovery(AStarPlanner(),reserved,safety,(4.5,4.5),(9.5,4.5),max_connector_m=2.1)
    assert r.recovered and r.candidates_checked>1 and r.entry_point[0]>=6.5
    assert_proof(r,reserved,safety,2.1)


def test_smoothing_never_shortcuts_across_recovery_entry():
    reserved,safety=maps()
    r=plan_with_recovery(AStarPlanner(),reserved,safety,(5.5,4.5),(8.5,7.5),max_connector_m=1.1)
    assert_proof(r,reserved,safety,1.1)
    assert len(r.points)>=3 and r.entry_point in r.points
    assert r.points[0]!=(r.entry_point)


@pytest.mark.parametrize("start,goal,reason",[
    ((-.5,4.5),(9.5,4.5),"start_outside_map"),
    ((5.5,4.5),(99.5,4.5),"goal_outside_map"),
    ((math.nan,4.5),(9.5,4.5),"nonfinite_endpoint"),
    ((5.5,4.5),(4.5,4.5),"goal_reserved_blocked"),
])
def test_bad_endpoints_have_no_commandable_recovery(start,goal,reason):
    reserved,safety=maps()
    r=plan_with_recovery(AStarPlanner(),reserved,safety,start,goal,max_connector_m=3)
    assert not r.plan.success and r.plan.reason==reason and not r.points


def test_start_violating_base_clearance_is_never_recovered():
    reserved,safety=maps(safety_obstacles=[(5,4)])
    r=plan_with_recovery(AStarPlanner(),reserved,safety,(5.5,4.5),(9.5,4.5),max_connector_m=3)
    assert not r.plan.success and r.plan.reason=="start_safety_blocked" and not r.points


def test_recovery_disabled_or_entry_beyond_distance_limit_fails():
    reserved,safety=maps()
    r=plan_with_recovery(AStarPlanner(),reserved,safety,(5.5,4.5),(9.5,4.5),max_connector_m=0)
    assert r.plan.reason=="recovery_disabled"
    r=plan_with_recovery(AStarPlanner(),reserved,safety,(5.5,4.5),(9.5,4.5),max_connector_m=.4)
    assert not r.plan.success and r.plan.reason=="recovery_no_entry_within_limit"


def test_entries_exist_but_none_reach_nominal_goal_fails_safely():
    reserved,safety=maps(blocked_columns=(4,5,8))
    r=plan_with_recovery(AStarPlanner(),reserved,safety,(4.5,4.5),(10.5,4.5),max_connector_m=2.1)
    assert not r.plan.success and not r.points and r.plan.reason=="recovery_no_route_from_entries"
    assert r.candidates_checked>0 and r.plan.expanded>0


def test_already_nominal_start_does_not_use_base_grid_to_bypass_no_route():
    reserved,safety=maps()
    r=plan_with_recovery(AStarPlanner(),reserved,safety,(2.5,4.5),(9.5,4.5),max_connector_m=10)
    assert not r.plan.success and r.plan.reason=="no_path" and not r.recovered


def test_inconsistent_nominal_and_safety_grids_are_not_accepted_as_safe():
    reserved,safety=maps(blocked_columns=(),safety_obstacles=[(5,4)])
    r=plan_with_recovery(AStarPlanner(),reserved,safety,(2.5,4.5),(9.5,4.5))
    assert not r.plan.success and r.plan.reason=="nominal_path_not_safe"


def test_search_and_candidate_limits_are_bounded_failures():
    reserved,safety=maps()
    r=plan_with_recovery(AStarPlanner(),reserved,safety,(4.5,4.5),(9.5,4.5),max_connector_m=3,max_search_cells=1)
    assert not r.plan.success and r.plan.reason=="recovery_search_limit"
    r=plan_with_recovery(AStarPlanner(),reserved,safety,(4.5,4.5),(9.5,4.5),max_connector_m=3,max_candidates=1)
    assert not r.plan.success and r.plan.reason=="recovery_candidate_limit"


@pytest.mark.parametrize("parameters",[{"max_connector_m":-.1},{"max_connector_m":math.inf},
    {"max_search_cells":0},{"max_candidates":0}])
def test_recovery_configuration_validation(parameters):
    reserved,safety=maps()
    with pytest.raises(ValueError):plan_with_recovery(AStarPlanner(),reserved,safety,(5.5,4.5),(9.5,4.5),**parameters)


def test_different_map_origins_or_resolution_cannot_be_combined():
    reserved,safety=maps()
    other=GridMap(safety.width,safety.height,safety.resolution,safety.data,origin_yaw=.1)
    with pytest.raises(ValueError):plan_with_recovery(AStarPlanner(),reserved,other,(5.5,4.5),(9.5,4.5))


def test_actual_failed_t2_corner_has_verified_short_safe_recovery():
    fixture=Path(__file__).parent/"data/recovery_wall_corner.json.gz"
    provenance=json.loads(fixture.with_suffix("").with_suffix(".provenance.json").read_text())
    assert hashlib.sha256(fixture.read_bytes()).hexdigest()==provenance["occupancy_grid_file_sha256"]
    data=json.loads(gzip.decompress(fixture.read_bytes()))
    ox,oy,_=data["origin_position_m"]
    raw=GridMap(data["width_cells"],data["height_cells"],data["resolution_m"],data["data"],ox,oy,unknown_policy="penalized")
    safety,reserved=raw.inflated(.5),raw.inflated(.6)
    transform=SE2(*provenance["map_from_odom_xyyaw"])
    start=transform.point(provenance["actual_odometry_xy_m"])
    goal=transform.point(provenance["first_route_target_odometry_xy_m"])
    assert safety.segment_free(start,start) and not reserved.segment_free(start,start)
    before=(safety.data,reserved.data)
    r=plan_with_recovery(AStarPlanner(),reserved,safety,start,goal,max_connector_m=.3)
    assert r.recovered
    assert_proof(r,reserved,safety,.3)
    assert (safety.data,reserved.data)==before
    assert r.connector_length_m<.15
