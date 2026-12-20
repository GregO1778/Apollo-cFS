"""Deliver unchanged signed sensor pulses, optionally grouped on paused cFS apps."""
def deliver(computer,address,count,positive,negative):
    if type(count) is not int:raise ValueError('Integer physical pulse count required')
    if not count:return
    grouped=getattr(computer,'bulk_sensor_feedback',False)
    if type(grouped) is not bool:raise ValueError('Explicit sensor grouping selection required')
    if grouped:
        bridge=getattr(computer,'bridge',None);target=getattr(computer,'target',None)
        if bridge is None or target not in ('CM','LM') or not bridge.states[target]['paused'] or bridge.states[target]['fault']:
            raise ValueError('Healthy paused cFS AGC required for grouped feedback')
        if 0o37<=address<=0o41 and (positive,negative)==(0,2):action,limit='pipa_batch',1000
        elif 0o32<=address<=0o34 and (positive,negative)==(0o21,0o23):action,limit='cdu_batch',128
        else:raise ValueError('Only original PIPA and fast CDU pulse kinds may be grouped')
        while count:
            part=max(-limit,min(limit,count));bridge.command(target,action,address,part);count-=part
    else:
        for _ in range(abs(count)):
            if computer.lib.cpu_pulse(address,positive if count>0 else negative):raise ValueError('Physical guidance sensor input rejected')
