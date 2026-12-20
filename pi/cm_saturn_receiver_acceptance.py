"""Original P51/P27/V46 CMC electrical receiver acceptance.

Synthetic rate load and analog gains; no connected Saturn flight is claimed.
"""
from original_runtime import Computer
from cm_saturn_dac import CmSaturnDac,estimate

def execute(c=None,vehicle=None,vehicle_feedback=None):
    if c is None:c=Computer('Artemis072')
    raw_advance=c.advance
    c.command(dict(command='wire_enable'))
    frames=[];states=[];receiver=vehicle.cm_control.receiver if vehicle else CmSaturnDac(estimate());commands=[]
    def drain():
        nonlocal receiver
        if vehicle:receiver=vehicle.cm_control.receiver
        rows=c.command(dict(command='wire_drain'))['frames'];frames.extend(rows)
        for frame in rows:
            receiver.consume(frame)
            out=receiver.output(iu_enabled=True,crew_cmc=True,coast=True,guidance_failed=False,connected=True)
            if out['active'] and any(out['values']):commands.append(dict(cycle=frame['cycle'],counts=receiver.counts[:],output=out))
    def move_vehicle():
        if vehicle:
            vehicle.advance(vehicle.seconds+.02)
            if vehicle_feedback:vehicle_feedback(vehicle.drain_inputs())
    def advance(t):
        for _ in range(round(t/.02)):
            raw_advance(.02,ceil_boundary=True);drain();move_vehicle()
    def keys(text):
        for k in text:
            c.command(dict(command='key',key={'V':'VERB','N':'NOUN','E':'ENTER','R':'RSET','P':'PRO'}.get(k,k)));drain()
        advance(2)
        states.append(dict(crew=text,state=c.status()))
    from cm_star_alignment import procedure
    schedule=procedure();now=0.
    for e in schedule['events']:
        advance(e['at']-now);now=e['at']
        if e['action']=='input':c.lib.cpu_input(e['address'],e['value'])
        elif e['action']=='optics_batch':c.command(dict(command='optics',axis='shaft' if e['address']==0o36 else 'trunnion',counts=e['value']))
        else:raise ValueError(e['action'])
    advance(schedule['duration']-now)
    assert c.status()['pgns_initialization']['reference_matrix_valid']==1
    keys('RV37E00E')
    c.lib.cpu_input(0o30,0o37777&~0o20400)
    raw_advance=c.advance
    def buffered_advance(seconds,ceil_boundary=False):
        steps=round(seconds/.02)
        if abs(steps*.02-seconds)>1e-8:raise ValueError('Exact 20 ms crew boundary required')
        for _ in range(steps):raw_advance(.02,ceil_boundary=True);drain();move_vehicle()
    c.advance=buffered_advance
    from agc_p27 import apply_block
    rate_address=6*0o400+(0o1710-0o1400)
    apply_block(c,rate_address,[0,256,0o77777^256,0]);drain()
    for text in ('V48E','V21E30000E','V34E','V46E'):keys(text)
    c.lib.cpu_input(0o31,0o37777&~1);advance(2)
    c.lib.cpu_input(0o31,0o37777);advance(2)
    result=dict(receiver=receiver.snapshot(),receiver_commands=commands,rate_load=dict(address=rate_address,words=[0,256,0o77777^256,0],basis='Explicit synthetic P27 bench load, not recovered Apollo 17 pad load'),states=states,final=c.status(),control_frames=[f for f in frames if f['address'] in (0o12,0o14,0o174,0o175,0o176)],flight_executed=False,physical_link_connected=False)
    result['passed']=bool(commands) and max(abs(row['output']['values'][1]) for row in commands)>0 and receiver.counts==[0,0,0] and receiver.fault is None
    if vehicle:
        result['vehicle']=vehicle.snapshot();result['physical_link_connected']=True
        result['physical_transport']='Wire stream sampled at shared 20 ms barriers; not sub-barrier analog timing'
    return result
