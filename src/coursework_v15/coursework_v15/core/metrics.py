from collections import defaultdict
import copy
import csv
from datetime import datetime, timezone
import hashlib
import json
import math
import os
import re
from pathlib import Path
import statistics
import uuid
from .geometry import point_error
from .planning import path_length, path_turns


def code_fingerprint(root):
    root=Path(root)
    if not root.is_dir():
        raise ValueError("code_root_missing")
    digest=hashlib.sha256(); count=0
    extensions={".py",".sh",".yaml",".yml",".json",".xml",".sdf",".world",".lua",".cfg",".config",".ini",".toml",".rviz"}
    excluded={"build","install","log","logs",".git","__pycache__",".pytest_cache",".venv",".runtime","runs","results"}
    paths = []
    for directory, subdirectories, files in os.walk(root):
        subdirectories[:] = [name for name in subdirectories if name not in excluded
                             and not re.fullmatch(r"session_\d{8}T\d{6}Z_[0-9a-f]{8}", name)
                             and not (Path(directory) / name).is_symlink()]
        paths.extend(Path(directory) / name for name in files if Path(name).suffix.lower() in extensions)
    for path in sorted(paths):
        if path.is_file():
            digest.update(path.relative_to(root).as_posix().encode()); digest.update(b"\0")
            digest.update(path.read_bytes()); digest.update(b"\0"); count+=1
    if not count:
        raise ValueError("no_source_files")
    return digest.hexdigest()


def _write_json(path,value):
    temporary=path.with_suffix(path.suffix+".tmp")
    temporary.write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False),encoding="utf-8")
    temporary.replace(path)


class RunLogger:
    TELEMETRY_FIELDS=("time_s","state","x_m","y_m","z_m","cmd_vx_mps","cmd_vy_mps","lidar_min_m","airborne")

    def __init__(self,output_root,config,code_root,scenario,run_id=None):
        self.run_id=run_id or datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")+"_"+uuid.uuid4().hex[:8]
        if not self.run_id or Path(self.run_id).name!=self.run_id or self.run_id in (".",".."):
            raise ValueError("invalid_run_id")
        self.directory=Path(output_root)/self.run_id
        self.directory.mkdir(parents=True,exist_ok=False)
        self.config=copy.deepcopy(config); self.scenario=scenario
        self.fingerprint=code_fingerprint(code_root)
        self._telemetry=(self.directory/"telemetry.csv").open("w",encoding="utf-8",newline="")
        self._writer=csv.DictWriter(self._telemetry,fieldnames=self.TELEMETRY_FIELDS); self._writer.writeheader()
        self._events=(self.directory/"events.jsonl").open("w",encoding="utf-8")
        self._previous_airborne=None; self._distance=0.0; self._horizontal_distance=0.0; self._minimum=None
        self._flight_start=None; self._flight_sim_start=None; self._finalized=False; self._last_time=None
        self.plans=[]; self.checkpoints=[]
        _write_json(self.directory/"config.json",self.config)
        self._manifest = {"schema_version":1,"run_id":self.run_id,"scenario":scenario,
                          "config":copy.deepcopy(self.config),"code_fingerprint_sha256":self.fingerprint,
                          "status":"running","created_utc":datetime.now(timezone.utc).isoformat(),
                          "evidence_kind":"simulation"}
        _write_json(self.directory/"manifest.json", self._manifest)
        _write_json(self.directory/"plans.json", self.plans)
        _write_json(self.directory/"checkpoints.json", self.checkpoints)

    def event(self,kind,now,**fields):
        if self._finalized:
            raise RuntimeError("run_already_finalized")
        if not math.isfinite(now):
            raise ValueError("invalid_event_time")
        self._events.write(json.dumps({"time_s":now,"event":kind,**fields},ensure_ascii=False,allow_nan=False)+"\n")
        self._events.flush()

    def start_flight(self,now,sim_time=None):
        if not math.isfinite(now) or (sim_time is not None and not math.isfinite(sim_time)):
            raise ValueError("invalid_flight_start")
        if self._flight_start is None:
            self._flight_start=now
            self._flight_sim_start=sim_time
            self.event("takeoff_started",now,simulation_time_s=sim_time)

    def telemetry(self,now,state,position,z,vx,vy,lidar_min,airborne=False):
        if self._finalized:
            raise RuntimeError("run_already_finalized")
        if not all(math.isfinite(v) for v in (now,*position,z,vx,vy)) or (self._last_time is not None and now<self._last_time):
            raise ValueError("invalid_telemetry")
        self._last_time=now
        valid_min=lidar_min if lidar_min is not None and math.isfinite(lidar_min) and lidar_min>0 else None
        if airborne:
            if self._previous_airborne is not None:
                horizontal=point_error(position,self._previous_airborne[:2])
                self._horizontal_distance+=horizontal
                self._distance+=math.hypot(horizontal,z-self._previous_airborne[2])
            self._previous_airborne=(*position,z)
            if valid_min is not None:
                self._minimum=valid_min if self._minimum is None else min(self._minimum,valid_min)
        else:
            self._previous_airborne=None
        self._writer.writerow(dict(zip(self.TELEMETRY_FIELDS,(now,str(getattr(state,"value",state)),*position,z,vx,vy,
                               "" if valid_min is None else valid_min,int(airborne)))))
        self._telemetry.flush()

    def record_plan(self,plan_result,smoothed_points,replan=False,goal_index=0,planning_ms=None,*,published_at=None,map_from_odom=None):
        if self._finalized:
            raise RuntimeError("run_already_finalized")
        if not plan_result.success:
            raise ValueError("cannot_record_failed_plan_as_accepted")
        points=tuple(smoothed_points)
        if not points:
            raise ValueError("empty_accepted_plan")
        metric={"goal_index":goal_index,"replan":bool(replan),"raw_cells":[list(c) for c in plan_result.cells],
                "raw_points":[list(p) for p in plan_result.points],"smoothed_points":[list(p) for p in points],
                "planned_path_m":path_length(points),"raw_path_m":path_length(plan_result.points),
                "planning_ms":plan_result.planning_ms if planning_ms is None else planning_ms,
                "expanded_cells":plan_result.expanded,
                "hv_transitions":plan_result.horizontal_vertical_transitions,
                "diagonal_transitions":plan_result.diagonal_transitions,"smoothed_turns":path_turns(points)}
        if published_at is not None and map_from_odom is not None:
            metric["published_monotonic_s"] = published_at
            metric["map_from_odom"] = [map_from_odom.x, map_from_odom.y, map_from_odom.yaw]
            metric["smoothed_points_odom"] = [list(map_from_odom.inverse().point(p)) for p in points]
        self.plans.append(metric); _write_json(self.directory/"plans.json",self.plans)
        return metric

    def checkpoint(self,index,target,actual,now,original_target=None):
        if any(c["index"]==index for c in self.checkpoints):
            raise ValueError("checkpoint_already_recorded")
        error=point_error(actual,target)
        if not math.isfinite(error):
            raise ValueError("invalid_checkpoint")
        entry={"index":index,"target_m":list(target),"actual_m":list(actual),"error_m":error,"time_s":now}
        if original_target is not None:
            entry.update(original_target_m=list(original_target),original_target_error_m=point_error(actual,original_target))
        self.checkpoints.append(entry); self.event("checkpoint",now,**entry)
        _write_json(self.directory/"checkpoints.json",self.checkpoints)
        return error

    def finalize(self,now,result,reason="",landed=False,sim_time=None):
        if self._finalized:
            return self.summary
        if not math.isfinite(now) or (self._flight_start is not None and now<self._flight_start):
            raise ValueError("invalid_finalize_time")
        success=result in ("success","complete","COMPLETE") and landed and not reason
        sim_duration = None
        if landed and self._flight_sim_start is not None and sim_time is not None:
            if not math.isfinite(sim_time) or sim_time < self._flight_sim_start:
                raise ValueError("nonmonotonic_simulation_time")
            sim_duration = sim_time - self._flight_sim_start
        self.event("run_finished",now,result=result,reason=reason,landed=landed,simulation_time_s=sim_time)
        summary={"schema_version":1,"run_id":self.run_id,"scenario":self.scenario,
                 "config":self.config,"code_fingerprint_sha256":self.fingerprint,"evidence_kind":"simulation",
                 "result":result,"success":success,"landed":bool(landed),"failure_reason":reason or None,
                 "planned_path_m":sum(p["planned_path_m"] for p in self.plans),
                 "initial_planned_path_m":sum(p["planned_path_m"] for p in self.plans if not p["replan"]),
                 "actual_distance_m":self._distance,"horizontal_distance_m":self._horizontal_distance,
                 "planning_ms":sum(p["planning_ms"] for p in self.plans),
                 "expanded_cells":sum(p["expanded_cells"] for p in self.plans),
                 "replans":sum(p["replan"] for p in self.plans),
                 "hv_transitions":sum(p["hv_transitions"] for p in self.plans),
                 "diagonal_transitions":sum(p["diagonal_transitions"] for p in self.plans),
                 "initial_hv_transitions":sum(p["hv_transitions"] for p in self.plans if not p["replan"]),
                 "initial_diagonal_transitions":sum(p["diagonal_transitions"] for p in self.plans if not p["replan"]),
                 "smoothed_turns":sum(p["smoothed_turns"] for p in self.plans),
                 "mission_time_s":now-self._flight_start if self._flight_start is not None and landed else None,
                 "mission_sim_time_s":sim_duration,
                 "observed_flight_elapsed_s":now-self._flight_start if self._flight_start is not None else None,
                 "min_lidar_m":self._minimum,"checkpoint_errors_m":[c["error_m"] for c in self.checkpoints],
                 "checkpoints":self.checkpoints,"accepted_plans":len(self.plans),
                 "metric_note":"Path and raw-grid counts sum accepted plans including replans; overlapping replans may overlap spatially. Flight distance is 3D odometry while airborne; horizontal_distance_m is its planar counterpart. Mission time ends only on confirmed landing."}
        _write_json(self.directory/"summary.json",summary)
        self._manifest.update(status="finished", result=result, success=success, landed=bool(landed),
                              failure_reason=reason or None, finished_utc=datetime.now(timezone.utc).isoformat())
        _write_json(self.directory/"manifest.json", self._manifest)
        self._telemetry.close(); self._events.close(); self._finalized=True; self.summary=summary
        return summary


def load_summaries(paths):
    records=[]; seen=set()
    for path in paths:
        value=json.loads(Path(path).read_text(encoding="utf-8"))
        if value.get("evidence_kind")!="simulation" or value.get("schema_version")!=1:
            raise ValueError("unsupported_or_non_simulation_summary")
        run_id=value.get("run_id")
        if not run_id or run_id in seen:
            raise ValueError("duplicate_or_missing_run_id")
        seen.add(run_id); records.append(value)
    return records


def aggregate_runs(records,speed_key="max_speed",require_same_version=True):
    records=list(records)
    if not records:
        return []
    if len({r["run_id"] for r in records})!=len(records):
        raise ValueError("duplicate_run_id")
    if require_same_version and len({r["code_fingerprint_sha256"] for r in records})!=1:
        raise ValueError("mixed_code_versions")
    groups=defaultdict(list); control=None
    for record in records:
        cfg=copy.deepcopy(record["config"])
        try:
            container=cfg
            components=speed_key.split(".")
            for part in components[:-1]:
                container=container[part]
            speed=container.pop(components[-1])
        except KeyError:
            raise ValueError("missing_speed_parameter") from None
        if not isinstance(speed,(int,float)) or not math.isfinite(speed) or speed<=0:
            raise ValueError("invalid_speed_parameter")
        signature=json.dumps(cfg,sort_keys=True,ensure_ascii=False,allow_nan=False)
        if control is None:
            control=signature
        if signature!=control:
            raise ValueError("other_experimental_parameters_changed")
        groups[speed].append(record)
    output=[]
    for speed,runs in sorted(groups.items()):
        row={"max_speed_mps":speed,"runs":len(runs),"successes":sum(bool(r["success"]) for r in runs),
             "run_ids":[r["run_id"] for r in runs],"code_fingerprint_sha256":runs[0]["code_fingerprint_sha256"]}
        for metric in ("planned_path_m","actual_distance_m","planning_ms","expanded_cells","replans","smoothed_turns",
                       "mission_time_s","initial_planned_path_m","mission_sim_time_s","min_lidar_m"):
            values=[r[metric] for r in runs if r.get(metric) is not None and math.isfinite(r[metric])]
            row[metric+"_n"]=len(values)
            row[metric+"_mean"]=statistics.mean(values) if values else None
            row[metric+"_std"]=statistics.stdev(values) if len(values)>1 else None
        output.append(row)
    return output
