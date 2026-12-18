from dataclasses import dataclass
from enum import Enum
import math


class State(str,Enum):
    WAIT_READY="WAIT_READY"
    PREARM="PREARM"
    GUIDED="GUIDED"
    ARM="ARM"
    TAKEOFF="TAKEOFF"
    HOVER="HOVER"
    PLANNING="PLANNING"
    FOLLOWING="FOLLOWING"
    STOPPING="STOPPING"
    REPLANNING="REPLANNING"
    LANDING="LANDING"
    COMPLETE="COMPLETE"
    ERROR="ERROR"


@dataclass(frozen=True)
class Transition:
    state: State
    actions: tuple = ()
    reason: str = ""


class MissionMachine:
    DEFAULT_TIMEOUTS={"readiness":30.,"prearm":90.,"service":10.,"takeoff":30.,"hover":3.,
                      "planning":10.,"leg":120.,"mission":600.,"landing":45.,"stopping":5.}

    def __init__(self,goal_count,timeouts=None,now=0.0):
        if not isinstance(goal_count,int) or goal_count<=0 or not math.isfinite(now):
            raise ValueError("invalid_mission_parameters")
        self.timeouts=dict(self.DEFAULT_TIMEOUTS); self.timeouts.update(timeouts or {})
        if any(k not in self.DEFAULT_TIMEOUTS for k in self.timeouts) or any(not math.isfinite(v) or v<=0 for v in self.timeouts.values()):
            raise ValueError("invalid_timeouts")
        self.goal_count=goal_count; self.goal_index=0; self.state=State.WAIT_READY
        self.entered_at=now; self.started_at=None; self.leg_started_at=None
        self.armed=False; self.airborne=False; self.failure_reason=""; self.last_time=now

    @property
    def terminal(self):
        return self.state in (State.COMPLETE,State.ERROR)

    def _move(self,state,now,actions=(),reason=""):
        self.state=state; self.entered_at=now
        return Transition(state,tuple(actions),reason)

    def _fail(self,reason,now):
        self.failure_reason=self.failure_reason or reason
        if self.state==State.LANDING:
            return self._move(State.ERROR,now,("zero","finalize_error"),self.failure_reason)
        if self.armed or self.airborne:
            return self._move(State.LANDING,now,("zero","land"),self.failure_reason)
        return self._move(State.ERROR,now,("zero","finalize_error"),self.failure_reason)

    def handle(self,event,now,reason=""):
        if not math.isfinite(now) or now<self.last_time:
            raise ValueError("nonmonotonic_time")
        self.last_time=now
        if self.terminal:
            return Transition(self.state,(),self.failure_reason)
        if self.state == State.LANDING and event in ("data_lost", "critical_obstacle", "abort"):
            if event == "abort":
                self.failure_reason = self.failure_reason or reason or event
            return Transition(self.state, reason=self.failure_reason)
        if event in ("service_failed","data_lost","critical_obstacle","abort"):
            return self._fail(reason or event,now)
        if event=="unexpected_disarm":
            self.armed=False; self.airborne=False
            self.failure_reason=self.failure_reason or reason or "unexpected_disarm"
            return self._move(State.ERROR,now,("zero","finalize_error"),self.failure_reason)
        transitions={
            (State.WAIT_READY,"ready"):(State.PREARM,("prearm",)),
            (State.PREARM,"service_ok"):(State.GUIDED,("guided",)),
            (State.GUIDED,"service_ok"):(State.ARM,("arm",)),
            (State.ARM,"service_ok"):(State.TAKEOFF,("takeoff",)),
            (State.TAKEOFF,"airborne"):(State.HOVER,("zero",)),
            (State.HOVER,"hover_done"):(State.PLANNING,("plan",)),
            (State.PLANNING,"plan_ok"):(State.FOLLOWING,()),
            (State.REPLANNING,"plan_ok"):(State.FOLLOWING,()),
            (State.FOLLOWING,"goal_reached"):(State.STOPPING,("zero","record_checkpoint")),
            (State.FOLLOWING,"path_blocked"):(State.REPLANNING,("zero","invalidate_path","plan")),
        }
        if event=="landed" and self.state==State.LANDING:
            self.armed=False; self.airborne=False
            target=State.ERROR if self.failure_reason else State.COMPLETE
            return self._move(target,now,("finalize_error" if self.failure_reason else "finalize_success",),self.failure_reason)
        if event=="stopped" and self.state==State.STOPPING:
            self.goal_index+=1
            if self.goal_index>=self.goal_count:
                return self._move(State.LANDING,now,("zero","land"))
            self.leg_started_at=now
            return self._move(State.PLANNING,now,("plan",))
        if event=="plan_failed" and self.state in (State.PLANNING,State.REPLANNING):
            return Transition(self.state,("zero",),reason or "no_path")
        entry=transitions.get((self.state,event))
        if entry:
            if self.state==State.ARM:
                self.armed=True; self.started_at=now; self.leg_started_at=now
            if event=="airborne":
                self.airborne=True
            return self._move(entry[0],now,entry[1],reason)
        return Transition(self.state,(),"ignored_event:"+event)

    def tick(self,now):
        if not math.isfinite(now) or now<self.last_time:
            raise ValueError("nonmonotonic_time")
        self.last_time=now
        if self.terminal:
            return Transition(self.state,(),self.failure_reason)
        if self.state!=State.LANDING and self.started_at is not None and now-self.started_at>self.timeouts["mission"]:
            return self._fail("mission_timeout",now)
        if self.state in (State.PLANNING,State.REPLANNING,State.FOLLOWING,State.STOPPING) and self.leg_started_at is not None and now-self.leg_started_at>self.timeouts["leg"]:
            return self._fail("leg_timeout",now)
        key={State.WAIT_READY:"readiness",State.PREARM:"prearm",State.GUIDED:"service",State.ARM:"service",
             State.TAKEOFF:"takeoff",State.HOVER:"hover",State.PLANNING:"planning",State.REPLANNING:"planning",
             State.LANDING:"landing",State.STOPPING:"stopping"}.get(self.state)
        if key and now-self.entered_at>self.timeouts[key]:
            if self.state==State.HOVER:
                return self.handle("hover_done",now)
            return self._fail(key+"_timeout",now)
        return Transition(self.state,(),self.failure_reason)
