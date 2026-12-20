"""Join four-computer recording events on elapsed simulation ticks.
An interval brackets an event. It makes no claim that the list sensed it.
"""
import bisect, math, gzip, json
from collections import Counter

SCALE=2048000
STAGES={0o2000000:'SIC',0o4000000:'SII',0o10000000:'SIVB',0o40000000:'IU'}
RELEASES={'SIC':('SIC','separated'),'SII':('SII','separated'),
          'SII_AFT':('SII','aft_interstage_released'),'TOWER':('TOWER','tower_released'),
          'SIVB_ULLAGE_PACK':('SIVB','ullage_package_released')}


def join(plant,selectors,packets):
    if not plant['passed'] or selectors!=plant['events'] or len(selectors)!=350:
        raise ValueError('Inconsistent connected selectors')
    lists={'CM':[],'LM':[]}
    with gzip.open(packets) as f:
        for line in f:
            k,b,c,w=json.loads(line)
            if not (b-1)*40960<c*24<=b*40960 or (lists[k] and lists[k][-1][0]>=24*c):
                raise ValueError('Invalid clock')
            lists[k].append((24*c,b,w[100]*16384+w[101]))
    if [len(lists[k]) for k in ('CM','LM')]!=[6381,6416]:
        raise ValueError('Missing list')
    def locate(t):
        result={}
        for k,rows in lists.items():
            i=bisect.bisect_right(rows,(t,math.inf))
            if not 0<i<len(rows):raise ValueError('Event outside recorded lists')
            result[k]=dict(before=rows[i-1],after=rows[i])
        return result
    timeline=[]
    counts=Counter()
    for i,x in enumerate(selectors,1):
        t=x['cycle']*168
        if x['sequence']!=i or (timeline and timeline[-1]['ticks']>t):
            raise ValueError('Selector sequence')
        key=STAGES[x['stage_mask']]+'/'+format(x['address'],'03o')
        counts[key]+=1
        timeline.append(dict(ticks=t,selector=key,sequence=i,lists=locate(t)))
    f=plant['final']
    missing=delivery_report(selectors,f['selector_delivery'])['incomplete_delivery']
    physical=f['propulsion']['events']
    by_event={}
    for x in physical:
        t=round(x['seconds']*SCALE)
        by_event.setdefault((x['stage'],x['kind']),[]).append(x['seconds'])
        timeline.append(dict(ticks=t,stage=x['stage'],event=x['kind'],lists=locate(t)))
    if len(physical)!=32 or len(f['releases'])!=5 or {x['name'] for x in f['releases']}!=set(RELEASES):
        raise ValueError('Incomplete physical history')
    for r in f['releases']:
        if by_event[RELEASES[r['name']]]!=[r['seconds']]:raise ValueError('Release time mismatch')
    burns=[]
    for stage in ('SIC','SII','SIVB'):
        starts=by_event[stage,'ignition_valve_open']
        stops=by_event[stage,'engine_out']
        if len(starts)!=len(stops) or len(starts)!=(2 if stage=='SIVB' else 1):
            raise ValueError('Burn count')
        for a,b in zip(starts,stops):
            if not (a<b and (not burns or a>burns[-1]['end'])):raise ValueError('Burn order')
            burns.append(dict(stage=stage,start=a,end=b,span_s=b-a))
    return dict(incomplete_delivery=missing,all_delivered=not missing,ticks_per_second=SCALE,selector_counts=counts,burns=burns,
                timeline=sorted(timeline,key=lambda x:x['ticks']),absolute_epoch_verified=False)

def exercise_missing(vehicle,events,missing):
    """Command-only receiver replay. No vehicle advancement or recovery credit."""
    from saturn_remaining_hardware import install, SaturnFlight
    model=SaturnFlight(install(vehicle))
    s=model.propulsion.stages['SIVB']
    devices=[model.restart_alert,model.command_receiver,model.propulsion.start_preparation,
             s['mixture'],s['repressurization'],s['tank_vents'],s['point_level']]
    receivers={type(device).__module__:device for device in devices}
    seen=Counter()
    for e in events:
        t=e['cycle']*168/SCALE
        key=STAGES[e['stage_mask']]+'/'+format(e['address'],'03o')
        while model.fcc.seconds<t:
            dt=min(.02,t-model.fcc.seconds)
            end=model.fcc.seconds+dt
            model.fcc.step(dt,[0.,0.,0.],[0.,0.,0.])
            model.propulsion.advance(end,0.,0.)
            model.restart_alert.advance(end)
            model.command_receiver.advance(end)
        point=model.selectors.consume(e,t)
        if key not in missing:continue
        for name in missing[key]['recipients']:
            if name=='saturn_fcc_selectors':
                if point is None:raise ValueError('Missing switch point')
            else:
                ok=receivers[name].command(e['address'],t)
                if not ok:raise ValueError((key,name,ok))
        seen[key]+=1
    if seen!={k:v['events'] for k,v in missing.items()}:raise ValueError('Partial delivery ambiguous')
    return dict(events=sum(seen.values()),addresses=len(seen),integrated=False)



def delivery_report(events,delivery):
    """Require exact observed counts and complete recipient histories."""
    expected=Counter()
    for i,e in enumerate(events,1):
        if e['sequence']!=i:raise ValueError('Broken selector order')
        expected[STAGES[e['stage_mask']]+'/'+format(e['address'],'03o')]+=1
    if not expected or set(expected)!=set(delivery):raise ValueError('Incomplete delivery inventory')
    gaps={}
    for key,n in expected.items():
        x=delivery[key]
        missed=x['missed_events']
        absent=set(x['required_consumers'])-set(x['delivered_to'])
        if (x['events']!=n or type(missed)!=int or not 0<=missed<=n or
            bool(missed)!=bool(x['missing_ever']) or not absent.issubset(x['missing_consumers'])
            or not set(x['missing_consumers']).issubset(x['missing_ever']) or
            not x['required_consumers'] and not missed):
            raise ValueError('Inconsistent recipient history '+key)
        if missed:gaps[key]=dict(events=missed,recipients=x['missing_ever'])
    lost=sum(x['events'] for x in gaps.values())
    return dict(complete=not gaps,total_events=len(events),complete_events=len(events)-lost,
                missed_events=lost,incomplete_delivery=gaps)
