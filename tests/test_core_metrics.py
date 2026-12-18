import copy
import csv
import json
import math
import pytest
from coursework_v15.core.grid import GridMap
from coursework_v15.core.planning import AStarPlanner,smooth_path
from coursework_v15.core.metrics import RunLogger,code_fingerprint,load_summaries,aggregate_runs


def logger(tmp_path,**kwargs):
    code=tmp_path/"source";code.mkdir(exist_ok=True);(code/"main.py").write_text("value=1\n")
    return RunLogger(tmp_path/"runs",{"max_speed":.7,"clearance":.5},code,"unit_test_only",**kwargs)


def plan():
    g=GridMap(10,10,1,[0]*100);p=AStarPlanner().plan(g,(.5,.5),(7.5,6.5))
    return p,smooth_path(g,p.points)


def test_code_hash_changes_for_source_but_not_generated_files(tmp_path):
    (tmp_path/"main.py").write_text("a=1")
    first=code_fingerprint(tmp_path)
    (tmp_path/"build").mkdir();(tmp_path/"build/generated.py").write_text("changed")
    (tmp_path/"notes.md").write_text("documentation")
    assert code_fingerprint(tmp_path)==first
    (tmp_path/"main.py").write_text("a=2")
    assert code_fingerprint(tmp_path)!=first


def test_code_hash_missing_or_empty_source_rejected(tmp_path):
    with pytest.raises(ValueError):code_fingerprint(tmp_path/"missing")
    with pytest.raises(ValueError):code_fingerprint(tmp_path)


def test_code_hash_ignores_supervisor_runtime_and_tracks_gui_config(tmp_path):
    (tmp_path/"main.py").write_text("a=1")
    runtime=tmp_path/".runtime";runtime.mkdir()
    active=runtime/"active.json";active.write_text('{"pid":1}')
    gui=tmp_path/"gui.config";gui.write_text("<gui><plugin name='A'/></gui>")
    first=code_fingerprint(tmp_path)
    active.write_text('{"pid":99,"phase":"LANDING"}')
    assert code_fingerprint(tmp_path)==first
    session = tmp_path / "custom_output/session_20261218T010000Z_a1b2c3d4"
    session.mkdir(parents=True)
    (session / "session_result.json").write_text('{"exit_code": 0}')
    assert code_fingerprint(tmp_path)==first
    gui.write_text("<gui><plugin name='B'/></gui>")
    assert code_fingerprint(tmp_path)!=first


def test_unique_run_id_and_configuration_snapshot(tmp_path):
    log=logger(tmp_path,run_id="audit_run")
    assert log.run_id=="audit_run"
    with pytest.raises(FileExistsError):logger(tmp_path,run_id="audit_run")
    log.config["max_speed"]=.9
    saved=json.loads((log.directory/"config.json").read_text())
    assert saved["max_speed"]==.7
    log.finalize(0,"not_started")


@pytest.mark.parametrize("run_id",["..",".","../escape",""])
def test_invalid_run_id_rejected(tmp_path,run_id):
    if run_id=="":
        log=logger(tmp_path,run_id=run_id);assert log.run_id;log.finalize(0,"not_started")
    else:
        with pytest.raises(ValueError):logger(tmp_path,run_id=run_id)


def test_telemetry_distance_lidar_and_duration_reconcile(tmp_path):
    log=logger(tmp_path);log.start_flight(10);log.start_flight(11)
    log.telemetry(10,"TAKEOFF",(0,0),0,0,0,.1,airborne=False)
    log.telemetry(11,"FOLLOWING",(0,0),1,.5,0,3,airborne=True)
    log.telemetry(12,"FOLLOWING",(3,4),1,.5,0,math.nan,airborne=True)
    log.telemetry(13,"LANDING",(3,4),0,0,0,2,airborne=True)
    log.telemetry(14,"LANDING",(30,40),0,0,0,.01,airborne=False)
    p,s=plan();log.record_plan(p,s);log.record_plan(p,s,replan=True)
    assert log.checkpoint(0,(3,4),(3.12,4.16),12,original_target=(4,4))==pytest.approx(.2)
    summary=log.finalize(15,"success",landed=True)
    assert summary["success"] and summary["mission_time_s"]==5
    assert summary["actual_distance_m"]==6 and summary["horizontal_distance_m"]==5
    assert summary["min_lidar_m"]==2
    assert summary["replans"]==1 and summary["accepted_plans"]==2
    assert summary["hv_transitions"]==2*(len(p.cells)-1)
    assert summary["initial_hv_transitions"]==len(p.cells)-1
    assert summary["diagonal_transitions"]==summary["initial_diagonal_transitions"]==0
    assert summary["checkpoints"][0]["original_target_error_m"]==pytest.approx(math.hypot(.88,.16))
    saved=json.loads((log.directory/"summary.json").read_text(encoding="utf-8"))
    assert saved==summary
    manifest=json.loads((log.directory/"manifest.json").read_text(encoding="utf-8"))
    assert manifest["status"]=="finished" and manifest["result"]=="success" and manifest["landed"]
    with (log.directory/"telemetry.csv").open() as fp:rows=list(csv.DictReader(fp))
    assert len(rows)==5 and rows[2]["lidar_min_m"]==""
    assert log.finalize(20,"error")==summary
    with pytest.raises(RuntimeError):log.event("late",20)
    with pytest.raises(RuntimeError):log.telemetry(20,"COMPLETE",(0,0),0,0,0,None)
    with pytest.raises(RuntimeError):log.record_plan(p,s)


def test_failure_duration_not_claimed_as_completed_landing(tmp_path):
    log=logger(tmp_path);log.start_flight(10)
    summary=log.finalize(12,"error",reason="land_refused",landed=False)
    assert not summary["success"] and summary["mission_time_s"] is None
    assert summary["observed_flight_elapsed_s"]==2 and summary["failure_reason"]=="land_refused"
    assert summary["min_lidar_m"] is None
    assert json.loads((log.directory/"plans.json").read_text()) == []
    assert json.loads((log.directory/"checkpoints.json").read_text()) == []
    manifest=json.loads((log.directory/"manifest.json").read_text())
    assert manifest["status"]=="finished" and manifest["failure_reason"]=="land_refused"


def test_startless_and_invalid_log_samples(tmp_path):
    log=logger(tmp_path)
    with pytest.raises(ValueError):log.start_flight(math.nan)
    with pytest.raises(ValueError):log.event("bad",math.inf)
    with pytest.raises(ValueError):log.telemetry(10,"X",(math.nan,0),0,0,0,None)
    log.telemetry(10,"X",(0,0),0,0,0,None)
    with pytest.raises(ValueError):log.telemetry(9,"X",(0,0),0,0,0,None)
    with pytest.raises(ValueError):log.checkpoint(0,(0,0),(math.nan,1),10)
    log.checkpoint(0,(0,0),(0,0),10)
    with pytest.raises(ValueError):log.checkpoint(0,(0,0),(0,0),11)
    log.start_flight(10)
    with pytest.raises(ValueError):log.finalize(9,"error")
    log.finalize(11,"error")


def test_failed_plan_and_empty_plan_not_logged_as_accepted(tmp_path):
    log=logger(tmp_path)
    g=GridMap(2,2,1,[100]*4)
    failed=AStarPlanner().plan(g,(.5,.5),(1.5,1.5))
    with pytest.raises(ValueError):log.record_plan(failed,[])
    p,s=plan()
    with pytest.raises(ValueError):log.record_plan(p,[])
    log.record_plan(p,s,planning_ms=123.5)
    assert log.finalize(0,"not_started")["planning_ms"]==123.5


def test_load_summaries_detects_duplicate_and_non_simulation_inputs(tmp_path):
    log=logger(tmp_path);log.finalize(0,"not_started");path=log.directory/"summary.json"
    assert load_summaries([path])[0]["run_id"]==log.run_id
    with pytest.raises(ValueError):load_summaries([path,path])
    invalid=tmp_path/"invalid.json";invalid.write_text(json.dumps({"schema_version":1,"evidence_kind":"fabricated"}))
    with pytest.raises(ValueError):load_summaries([invalid])


def record(run_id,speed=.7,success=True,mission=10):
    return {"run_id":run_id,"config":{"motion":{"max_speed_mps":speed},"clearance":.5},
            "code_fingerprint_sha256":"abc","success":success,"mission_time_s":mission,
            "planned_path_m":8,"actual_distance_m":10,"planning_ms":2,"expanded_cells":100,
            "replans":0,"smoothed_turns":2,"min_lidar_m":None}


def test_aggregation_uses_actual_repeat_counts_sample_std_and_missing_values():
    runs=[record("a",.5,mission=10),record("b",.5,mission=14),record("c",.7,False,None),record("d",.9,mission=9)]
    rows=aggregate_runs(runs,speed_key="motion.max_speed_mps")
    assert len(rows)==3 and rows[0]["runs"]==2 and rows[0]["mission_time_s_mean"]==12
    assert rows[0]["mission_time_s_std"]==pytest.approx(math.sqrt(8))
    assert rows[1]["runs"]==1 and rows[1]["successes"]==0
    assert rows[1]["mission_time_s_n"]==0 and rows[1]["mission_time_s_mean"] is None
    assert rows[0]["min_lidar_m_mean"] is None and rows[0]["min_lidar_m_std"] is None
    assert aggregate_runs([])==[]


def test_aggregation_rejects_mixed_versions_duplicate_ids_and_other_changed_parameters():
    first=record("a");second=record("b",.9)
    second["code_fingerprint_sha256"]="different"
    with pytest.raises(ValueError,match="mixed_code_versions"):aggregate_runs([first,second],"motion.max_speed_mps")
    assert len(aggregate_runs([first,second],"motion.max_speed_mps",require_same_version=False))==2
    with pytest.raises(ValueError,match="duplicate_run_id"):aggregate_runs([first,first],"motion.max_speed_mps")
    second=record("b",.9);second["config"]["clearance"]=.6
    with pytest.raises(ValueError,match="other_experimental_parameters_changed"):aggregate_runs([first,second],"motion.max_speed_mps")


def test_aggregation_rejects_missing_or_invalid_speed():
    r=record("a")
    with pytest.raises(ValueError,match="missing_speed_parameter"):aggregate_runs([r],"max_speed")
    for speed in (0,math.inf,"0.7"):
        r["config"]["motion"]["max_speed_mps"]=speed
        with pytest.raises(ValueError,match="invalid_speed_parameter"):aggregate_runs([r],"motion.max_speed_mps")


def test_simulation_duration_initial_length_and_plan_pose(tmp_path):
    from coursework_v15.core.geometry import SE2
    log = logger(tmp_path)
    log.start_flight(10.,sim_time=5.)
    found,points = plan()
    frame = SE2(10,0)
    log.record_plan(found,points,published_at=15.,map_from_odom=frame)
    log.record_plan(found,points,replan=True,published_at=20.,map_from_odom=frame)
    summary = log.finalize(35.,'success',landed=True,sim_time=21.)
    assert summary["mission_time_s"] == 25.
    assert summary["mission_sim_time_s"] == 16.
    assert summary["planned_path_m"] == 2 * summary["initial_planned_path_m"]
    first = log.plans[0]
    assert first["published_monotonic_s"] == 15.
    assert first["smoothed_points_odom"][0] == [points[0][0]-10,points[0][1]]
