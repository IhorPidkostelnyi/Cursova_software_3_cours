import math


class FreshnessMonitor:
    def __init__(self, limits):
        if not limits or any(not math.isfinite(v) or v<=0 for v in limits.values()):
            raise ValueError("invalid_freshness_limits")
        self.limits=dict(limits); self.stamps={}

    def update(self,name,stamp):
        if name not in self.limits or not math.isfinite(stamp):
            raise ValueError("invalid_freshness_sample")
        self.stamps[name]=stamp

    def check(self,now):
        if not math.isfinite(now):
            raise ValueError("invalid_now")
        return tuple(name for name,limit in self.limits.items()
                     if name not in self.stamps or not -1e-12<=now-self.stamps[name]<=limit+1e-12)


def valid_scan_min(ranges, range_min, range_max, self_filter_radius=0.0):
    if not 0<=range_min<range_max or self_filter_radius<0:
        raise ValueError("invalid_scan_limits")
    valid=[r for r in ranges if math.isfinite(r) and range_min<=r<=range_max and r>self_filter_radius]
    return min(valid) if valid else None


def lidar_stop_required(minimum, speed, clearance, reaction_time, braking_accel):
    if clearance<0 or reaction_time<0 or braking_accel<=0 or speed<0:
        raise ValueError("invalid_stop_parameters")
    if minimum is None or not math.isfinite(minimum):
        return True
    return minimum < clearance+speed*reaction_time+speed*speed/(2*braking_accel)

