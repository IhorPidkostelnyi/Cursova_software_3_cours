import math
import pytest
from coursework_v15.core.mission import MissionMachine,State
from coursework_v15.core.safety import FreshnessMonitor,valid_scan_min,lidar_stop_required


def to_state(state,goals=2):
    m=MissionMachine(goals,now=0)
    for event in ("ready","service_ok","service_ok","service_ok","airborne","hover_done","plan_ok"):
        if m.state==state:return m
        m.handle(event,m.last_time+1)
    assert m.state==state
    return m


def test_full_multi_goal_mission_zero_before_checkpoint_then_advance():
    m=to_state(State.FOLLOWING)
    r=m.handle("goal_reached",8)
    assert r.state==State.STOPPING and r.actions==("zero","record_checkpoint") and m.goal_index==0
    assert m.handle("stopped",9).actions==("plan",) and m.goal_index==1
    m.handle("plan_ok",10);m.handle("goal_reached",11)
    assert m.handle("stopped",12).actions==("zero","land")
    assert m.state==State.LANDING and not m.terminal
    assert m.handle("service_ok",13).state==State.LANDING
    r=m.handle("landed",14)
    assert r.state==State.COMPLETE and r.actions==("finalize_success",) and m.terminal
    assert m.handle("path_blocked",15).actions==()
    assert m.tick(16).actions==()


def test_replanning_invalidates_and_stops_before_new_plan():
    m=to_state(State.FOLLOWING)
    r=m.handle("path_blocked",8)
    assert r.state==State.REPLANNING and r.actions==("zero","invalidate_path","plan")
    entered=m.entered_at
    assert m.handle("plan_failed",9,reason="no_path").actions==("zero",)
    assert m.entered_at==entered
    assert m.handle("plan_ok",10).state==State.FOLLOWING


@pytest.mark.parametrize("state",[State.PREARM,State.GUIDED,State.ARM])
def test_service_refusal_before_arm_is_terminal(state):
    m=to_state(state);r=m.handle("service_failed",m.last_time+1,reason="service_refused")
    assert r.state==State.ERROR and r.actions==("zero","finalize_error")
    assert m.failure_reason=="service_refused"


def test_landing_continues_through_repeated_navigation_failure():
    mission = MissionMachine(1)
    mission.armed = True
    assert mission.handle("data_lost", 1, "stale_odometry").state == State.LANDING
    assert mission.handle("data_lost", 2, "missing_map").actions == ()
    assert mission.handle("abort", 3, "operator_interrupt").state == State.LANDING
    result = mission.handle("landed", 4)
    assert result.state == State.ERROR
    assert result.reason == "stale_odometry"
    assert result.actions == ("finalize_error",)


@pytest.mark.parametrize("event",["service_failed","data_lost","critical_obstacle","abort"])
@pytest.mark.parametrize("state",[State.TAKEOFF,State.HOVER,State.FOLLOWING])
def test_airborne_or_armed_error_requests_land_and_preserves_failure(event,state):
    m=to_state(state);r=m.handle(event,m.last_time+1,reason="injected_fault")
    assert r.state==State.LANDING and r.actions==("zero","land")
    r=m.handle("landed",m.last_time+1)
    assert r.state==State.ERROR and r.reason=="injected_fault" and r.actions==("finalize_error",)


def test_landing_service_refusal_stops_commands_and_records_reason():
    m=to_state(State.FOLLOWING);m.handle("abort",8,reason="first_failure")
    r=m.handle("service_failed",9,reason="land_refused")
    assert r.state==State.ERROR and m.failure_reason=="first_failure"
    assert r.actions==("zero","finalize_error")
    assert m.handle("service_ok",10).actions==()


def test_unexpected_disarm_has_explicit_failure_and_no_further_commands():
    m=to_state(State.FOLLOWING);r=m.handle("unexpected_disarm",8)
    assert r.state==State.ERROR and r.reason==m.failure_reason=="unexpected_disarm"
    assert not m.armed and not m.airborne
    assert m.tick(100).actions==()


@pytest.mark.parametrize("state,key",[(State.WAIT_READY,"readiness"),(State.PREARM,"prearm"),
    (State.GUIDED,"service"),(State.ARM,"service"),(State.TAKEOFF,"takeoff"),(State.PLANNING,"planning")])
def test_state_timeout_boundary_and_safe_action(state,key):
    m=to_state(state);deadline=m.entered_at+m.timeouts[key]
    assert m.tick(deadline).state==state
    r=m.tick(deadline+.001)
    assert r.reason==key+"_timeout"
    assert r.state==(State.LANDING if m.armed else State.ERROR)


def test_hover_duration_automatically_requests_plan_not_error():
    m=to_state(State.HOVER)
    r=m.tick(m.entered_at+m.timeouts["hover"]+.01)
    assert r.state==State.PLANNING and r.actions==("plan",)


def test_no_path_deadline_not_reset_by_retries():
    m=to_state(State.PLANNING);began=m.entered_at
    for i in range(1,10):m.handle("plan_failed",began+i)
    r=m.tick(began+10.01)
    assert r.state==State.LANDING and r.reason=="planning_timeout"


def test_no_route_update_after_blockage_timeout():
    m=to_state(State.FOLLOWING);m.handle("path_blocked",8)
    r=m.tick(18.01)
    assert r.state==State.LANDING and r.reason=="planning_timeout"


def test_leg_and_whole_mission_timeout_are_independent():
    m=to_state(State.FOLLOWING);m.timeouts["leg"]=4
    assert m.tick(8.1).reason=="leg_timeout"
    m=to_state(State.FOLLOWING);m.timeouts["mission"]=4;m.timeouts["leg"]=100
    assert m.tick(8.1).reason=="mission_timeout"


def test_stopping_and_landing_deadline_fail_safely():
    m=to_state(State.FOLLOWING);m.handle("goal_reached",8)
    assert m.tick(13.01).reason=="stopping_timeout"
    assert m.tick(m.entered_at+m.timeouts["landing"]+.01).state==State.ERROR


def test_late_service_completion_does_not_advance_wrong_state():
    m=to_state(State.FOLLOWING)
    r=m.handle("service_ok",8)
    assert r.state==State.FOLLOWING and r.actions==() and r.reason.startswith("ignored_event")


@pytest.mark.parametrize("args",[{"goal_count":0},{"goal_count":2,"now":math.nan},
    {"goal_count":2,"timeouts":{"bogus":5}},{"goal_count":2,"timeouts":{"service":0}}])
def test_mission_rejects_invalid_configuration(args):
    with pytest.raises(ValueError):MissionMachine(**args)


def test_mission_rejects_time_reversal():
    m=MissionMachine(2,now=10)
    with pytest.raises(ValueError):m.tick(9)
    with pytest.raises(ValueError):m.handle("ready",math.nan)


def test_freshness_missing_exact_limit_stale_and_future_timestamp():
    f=FreshnessMonitor({"odom":.5,"map":2.,"lidar":.3,"tf":.5})
    assert set(f.check(10))=={"odom","map","lidar","tf"}
    for name in f.limits:f.update(name,10)
    assert f.check(10.3)==()
    assert f.check(10.301)==("lidar",)
    f.update("lidar",20)
    assert "lidar" in f.check(10.4)
    assert set(f.check(13))==set(f.limits)


@pytest.mark.parametrize("limits",[{}, {"odom":0},{"odom":math.inf}])
def test_freshness_parameter_validation(limits):
    with pytest.raises(ValueError):FreshnessMonitor(limits)


def test_freshness_update_validation():
    f=FreshnessMonitor({"odom":1})
    with pytest.raises(ValueError):f.update("wrong",1)
    with pytest.raises(ValueError):f.update("odom",math.nan)
    with pytest.raises(ValueError):f.check(math.nan)


def test_lidar_filters_invalid_returns_and_self_hits():
    scan=[math.nan,math.inf,-math.inf,-1,0,.1,.2,.4,3,31]
    assert valid_scan_min(scan,.1,30)==.1
    assert valid_scan_min(scan,.1,30,self_filter_radius=.3)==.4
    assert valid_scan_min([math.nan,math.inf,0],.1,30) is None
    with pytest.raises(ValueError):valid_scan_min([],10,1)


def test_stopping_distance_includes_reaction_and_braking():
    assert lidar_stop_required(1.19,1.,.5,.2,1)
    assert not lidar_stop_required(1.2,1.,.5,.2,1)
    assert lidar_stop_required(None,0,.5,.2,1)
    assert lidar_stop_required(math.nan,0,.5,.2,1)
    with pytest.raises(ValueError):lidar_stop_required(1,1,.5,.2,0)


def test_replanning_transition_keeps_the_trigger():
    machine = to_state(State.FOLLOWING)
    change = machine.handle("path_blocked", 8, "lidar_obstacle_on_active_path")
    assert change.state == State.REPLANNING
    assert change.reason == "lidar_obstacle_on_active_path"
    assert change.actions[:2] == ("zero", "invalidate_path")
