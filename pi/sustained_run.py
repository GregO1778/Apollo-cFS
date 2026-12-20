"""Bounded lockstep execution. Wall-time measurements do not certify realtime."""
import math
from procedure_schedule import tick

def limits(seconds,wall_seconds=300):
    count=tick(seconds)
    if not 1 <= count <= 180000:
        raise ValueError('Run duration must be 0.02 to 3600 simulation seconds')
    if type(wall_seconds) not in (int,float) or not math.isfinite(wall_seconds) or not 1 <= wall_seconds <= 3600:
        raise ValueError('Wall-time limit must be 1 to 3600 seconds')
    return count,float(wall_seconds)

class RunTiming:
    def __init__(self,start,sequence,count,wall_limit):
        self.start=start
        self.data=dict(start_sequence=sequence,target_sequence=sequence+count,
                      completed_intervals=0,requested_seconds=count/50,
                      wall_limit_seconds=wall_limit,wall_seconds=0.0,
                      max_interval_wall_seconds=0.0,intervals_over_20ms=0,
                      simulated_seconds_per_wall_second=None,
                      status='running',real_time_qualified=False)
    def update(self,before,after):
        d=self.data
        duration=max(0.0,after-before)
        d['completed_intervals']+=1
        d['max_interval_wall_seconds']=max(d['max_interval_wall_seconds'],duration)
        d['intervals_over_20ms']+=int(duration>.02)
        self.elapsed(after)
    def elapsed(self,now):
        d=self.data
        d['wall_seconds']=max(0.0,now-self.start)
        d['simulated_seconds_per_wall_second']=(d['completed_intervals']/50/d['wall_seconds'] if d['wall_seconds'] else None)
