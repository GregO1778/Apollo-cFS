"""Assess only nominal insertion and coast authority, never abort qualification."""
import hashlib
import json
import sys
from pathlib import Path
from lm_powered_acceptance import assess_ascent


def assess(result):
    v = result['vehicle']
    before = result['prelaunch']
    contacts = before['gear']['last']['contacts']
    event, = v['stage_events']
    seq = v['staging_sequence']
    context = result['mission_context']
    insertion = assess_ascent(result)
    checks = dict(
        support=before['gear']['attached'] and len(contacts)==4 and all(x['normal_force_n']>0 for x in contacts),
        release=seq['released'] and seq['deadfaced'] and not v['landing_gear']['attached']
            and event['landing_radar_detached'] and event['descent_propulsion_detached']
            and abs(event['seconds']-before['seconds']-.035)<1e-7,
        relays=all([e['event'] for e in seq['events'] if e['channel']==ch] ==
                   ['structural_release_and_deadface','K3','cable_cut'] for ch in 'AB'),
        mass_balance=abs(before['mass']-event['released_mass_kg']-event['retained_mass_kg'])<1e-6,
        live_p12=any(x['dsky']['program']=='12' and x['engine_force_n']>0 and x['seconds']>event['seconds']
                     for x in result['trace']),
        clock=abs(context['computer_seconds']-v['seconds'])<1e-7,
        insertion=insertion['passed'])
    if 'continuation' in result:
        rows=result['continuation']['records']
        checks.update(
            coast=[x['authority'] for x in rows]==['ags']*100+['pgns']*100,
            contacts=all(x['channel30']&4 and bool(x['channel30']&0o1000)==(i<100) for i,x in enumerate(rows)),
            advancing=all(a[k]<b[k] for a,b in zip(rows,rows[1:]) for k in ('lm','ags','seconds')),
            fp8_writing=rows[99]['ags_outputs']>rows[0]['ags_outputs'],
            handback=all(x['words']==[0,0] for x in rows[100:]),
            duration=all(abs(rows[i+99]['seconds']-rows[i]['seconds']-1.98)<.001 for i in (0,100)))
    return dict(checks=checks,scope_passed=all(checks.values()),insertion=insertion,
                scope='Nominal landed stack and optional disarmed native coast transfer only',
                navigation_qualified=False,abort_qualified=False)


if __name__=='__main__':
    src=Path(sys.argv[1])
    data=src.read_bytes()
    report=assess(json.loads(data))
    report.update(source=src.name,sha256=hashlib.sha256(data).hexdigest())
    with Path(sys.argv[2]).open('x') as out:
        json.dump(report,out,indent=2)
    print(report['checks'])
    sys.exit(int(not report['scope_passed']))


def assess_interruption(result):
    """The failure branch must show a real shortfall before FP8 takes over."""
    base=assess({k:v for k,v in result.items() if k!='continuation'})
    checks={k:v for k,v in base['checks'].items() if k!='insertion'}
    early=result['interruption']
    backup=result['continuation']
    proof=backup['proof']
    rows=backup['samples']
    burns=[i for i,x in enumerate(rows) if x['force']>0]
    checks.update(
        power_sequence=backup['passed'] and all(backup['checks'].values()),
        preceding_state=early['seconds']>result['prelaunch']['seconds'] and early['fuel']>rows[0]['fuel']
             and abs(result['vehicle']['fuel_kg']-rows[0]['fuel'])<1e-7,
        transfer_words=len(proof['transfer']['expected'])==16 and proof['transfer']['expected']==proof['transfer']['received'],
        cdu_recovered=all(e['asserted_cycle']<e['reacquired_cycle'] for e in proof['zero_events']),
        shortfall=base['insertion']['errors']['speed_m_s'] < -25 and early['force']>0 and early['program']=='12',
        navigation=proof['tracking_update']['passed'] and proof['transfer']['passed'] and
            proof['transfer']['data_consumed'] and proof['alignment']['passed'] and
            abs(proof['delta'])<=2.1 and 0<=proof['age']<=300 and
            len(proof['errors'])==6 and all(abs(x)<=b for x,b in zip(proof['errors'],
                [512*.3048+.001*proof['age']**2]*3+[.5*.3048+.002*proof['age']]*3)),
        burn=bool(burns) and all(rows[i]['authority']=='ags' and rows[i]['mode']=='auto' for i in burns)
            and rows[0]['fuel']>rows[-1]['fuel']>0,
        ignition=any(x['authority']=='ags' and not x['discrete']&0o2000 and x['discrete']&0o1000 for x in rows),
        shutdown=bool(burns) and any(x['discrete']&0o2000 and not x['discrete']&0o1000 and
            x['mode']=='auto' and x['force']==0 for x in rows[burns[-1]+1:]),
        return_safe=len(rows)>=100 and all(x['authority']=='pgns' and x['channel30']&0o1004==4
            and x['force']==0 for x in rows[-100:]),
        clocks=all(b['lm_cycles']>a['lm_cycles'] and b['ags_cycles']>a['ags_cycles']
                   for a,b in zip(rows,rows[1:])),automatic=backup['checks']['automatic'])
    return dict(scope_passed=all(checks.values()),checks=checks,shortfall=base['insertion']['errors'],
                scope='Interrupted P12 backup operation. Nominal insertion assessed separately.')
