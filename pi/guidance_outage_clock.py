"""Bounded retained-platform outage clock entry; engineering recovery envelope."""
from procedure_schedule import tick

def plan(seconds):
    ticks=tick(seconds)
    if not 1<=ticks<=2999:raise ValueError('Recovery outage must be 0.02 through 59.98 seconds on a 20 ms boundary')
    centiseconds=2*ticks
    registers=['+00000','+00000',f'+{centiseconds:05d}']
    return dict(ticks=ticks,seconds=ticks/50,centiseconds=centiseconds,registers=registers,keys='V25E'+''.join(word+'E' for word in registers))


def retained_offset(history):
    """Validate accepted isolation chronology and sum retained AEA clock loss."""
    total=0.;last=-1.
    for entry in history:
        q=entry['isolation'];events=[e for e in q['events'] if e['event']=='guidance_supply_switch_on']
        if entry['acceptance']['passed'] is not True or len(events)!=1:raise ValueError('Unqualified prior recovery')
        start=q['isolated_at_s'];stop=events[0]['seconds'];end=entry['seconds']
        import math
        if not all(type(x) in (int,float) and math.isfinite(x) for x in (start,stop,end)) or not last<=start<stop<=end:raise ValueError('Invalid prior recovery chronology')
        total+=plan(round((stop-start)*50)/50)['seconds']
        if abs((stop-start)*50-round((stop-start)*50))>5e-7:raise ValueError('Prior outage off scheduler boundary')
        last=end
    return total
