"""Re-evaluate a healthy orbital handback from raw samples and FP8 targets."""
import math
from ags_orbit_acceptance import assess
from ags_powered_abort import clock_continuity


def audit(record):
    init=record['initialization']
    flight=record['flight']
    rows=flight['trace']
    nav=init['navigation']
    orbit=assess(rows)
    event,=[e for e in flight['commands'] if e.get('event')=='crew_return_pgns']
    switch=event['seconds']
    stage,=flight['final']['stage_events']
    engines=[row['vehicle']['ascent_engine'] for row in rows]
    clocks=flight['clock_evidence']['computers']
    start={k:clocks[k]['start_cycles'] for k in ('LM','AGS')}
    end={k:clocks[k]['end_cycles'] for k in start}
    checks=dict(
        navigation=all(init['checks'].get(k) is True for k in ('transfer','bounded_transfer_reference','alignment','navigation'))
            and len(nav['actual'])==len(nav['expected'])==len(nav['bounds'])==6
            and all(abs(a-b)<=limit for a,b,limit in zip(nav['actual'],nav['expected'],nav['bounds'])),
        samples=all(abs(row['seconds']-(i+1)/5)<1e-6 for i,row in enumerate(rows)),
        clocks=clock_continuity(start,end,flight['attachment_epoch'],round(rows[-1]['seconds'],1))['passed'],
        backup_powered=any(e['authority']=='ags' and e['average_thrust_n']>0 and row['seconds']>stage['seconds']
                           for e,row in zip(engines,rows)),
        orbit=orbit['passed'],
        disarmed=event['channel30']&0o1014==0o14,
        healthy=flight['pgns_sensor_failure_injected'] is False and flight['checks']['retained_pgns_alignment'] is True,
        order=stage['seconds']<orbit['cutoff']['seconds']<=switch-10+1e-6 and rows[-1]['seconds']>=switch+2-1e-6,
        authority=all(e['authority']==('ags' if row['seconds']<=switch+1e-6 else 'pgns')
                      for row,e in zip(rows,engines)),
        no_restart=all(not e['maintained_on'] and not e['valve_enabled'] and e['average_thrust_n']==0
                       for row,e in zip(rows,engines) if row['seconds']>switch+1e-6),
        propellant=all(math.isfinite(b['burned_kg']) and b['burned_kg']>=a['burned_kg']
                       for a,b in zip(engines,engines[1:])))
    return dict(passed=all(checks.values()),checks=checks,cutoff=orbit['cutoff'],handback_seconds=switch,
                samples=len(rows),scope='Synthetic healthy PGNS orbital abort only')


def verify_bundle(path):
    import json,tarfile,hashlib
    with tarfile.open(path) as bundle:
        def read(name):
            return json.load(bundle.extractfile(name))
        native=read('healthy/native.json')
        cfs=read('healthy/cfs/summary.json')
        record=cfs['orbital_abort']
        reports={k:read(k+'/summary.json') for k in ('healthy','orbit','handoff')}
    checks=dict(cfs=cfs['passed'],runtime=cfs['runtime_unchanged'],build=cfs['build_modules_unchanged'],
                equality=native['flight']==record['flight'],
                navigation=native['initialization']['navigation']==record['initialization']['navigation'],
                summaries=all(r['passed'] for r in reports.values()))
    replay=audit(record)
    f=record['flight']
    event=f['commands'][-1]
    engine=f['trace'][-1]['vehicle']['ascent_engine']
    mutations={}
    for obj,key,value in [(event,'channel30',0),(event,'seconds',60),(engine,'authority','ags'),
                          (engine,'average_thrust_n',1),(engine,'burned_kg',0),
                          (f['trace'][1],'seconds',0),(f,'pgns_sensor_failure_injected',True),
                          (record['initialization']['navigation']['actual'],0,1e10)]:
        old=obj[key]
        try:
            obj[key]=value
            mutations[str(len(mutations)+1)+'_'+str(key)]=not audit(record)['passed']
        finally:
            obj[key]=old
    return dict(passed=all(checks.values()) and replay['passed'] and all(mutations.values()),
                replay=replay,checks=checks,rejected=mutations,sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                note='Nested orbital evaluator used a fixed failed-PGNS caption. Healthy replay verifies actual sensor failure flag, alignment and authority.',
                reports={k:r['passed'] for k,r in reports.items()})
