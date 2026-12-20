"""Published navigation subset and original V70/V73 acceptance, native or cFS.

Clock increments and spacecraft vectors are synthetic acceptance inputs.
This closes transport/clock integration, not historical navigation validation.
"""
import argparse
import copy
from fractions import Fraction
import hashlib
import json
from pathlib import Path
from agc_clock_initialization import clock_keys, signed
from agc_state_units import state_words
from apollo17_navigation_load import verify
from p27_inputs import block_keys, KEYS
from procedure_schedule import validate, tick

ROOT=Path(__file__).resolve().parent
FIELDS={'X789':'planetary_correction_words','-AYO,AXO':'earth_orientation_words',
        'UNITW':'earth_orientation_words','504LM':'libration_words','RLS':'landing_site_words'}
CASES=((False,12345,False),(False,12345,True),(False,-2345,True),
       (True,123,False),(True,123,True),(True,-123,True))


def build():
    sources=verify()
    p=dict(name='Verified navigation subset and correlated original V70/V73 updates',
           duration=0,events=[],checks=[])
    cases=[];ends=[];loaded_words=0
    for computer,load in sources['loads'].items():
        now=100
        def check(field,values):
            path=['state','pgns_initialization',field]
            items=enumerate(values) if isinstance(values,list) else [(None,values)]
            for i,value in items:
                p['checks'].append(dict(at=now/50,computer=computer,
                    path=path+([] if i is None else [i]),equals=value))
        def keys(sequence):
            nonlocal now
            for key in sequence:
                p['events'].append(dict(at=now/50,computer=computer,action='input',address=0o15,value=KEYS[key]))
                p['events'].append(dict(at=(now+10)/50,computer=computer,action='input',address=0o15,value=0))
                now+=15
            now+=50
        check('reference_matrix_valid',0)
        keys(['RSET','VERB','3','7','ENTER','0','0','ENTER'])
        blocks=[('tephem_words',load['tephem_address'],load['tephem_words'])]
        if 'matrix_words' in load:blocks.append(('reference_matrix',load['matrix_address'],load['matrix_words']))
        for b in sources['navigation_parameters']['computers'][computer]['blocks']:
            if b['loadable']:blocks.append((FIELDS[b['name']],b['address'],b['words']))
        for field,address,words in blocks:
            keys(block_keys(address,words));check(field,words);check('reference_matrix_valid',0)
            loaded_words+=len(words)
        vector=state_words([1800000,0,0],[0,1500,0],600,'moon')['words']
        for vehicle,identifier in (('LM',0o77775),('CSM',2)):
            keys(block_keys(0o1501,[identifier]+vector))
            check('lm_state_vector' if vehicle=='LM' else 'csm_state_vector',vector)
            check('update_request',0)
        for liftoff,delta,commit in CASES:
            before=now/50
            check('reference_matrix_valid',0)
            keys(clock_keys(delta,liftoff,commit))
            check('reference_matrix_valid',0)
            cases.append(dict(computer=computer,before=before,after=now/50,
                              liftoff=liftoff,delta=delta,commit=commit))
        for field,address,words in blocks:check(field,words)
        check('lm_state_vector',vector);check('csm_state_vector',vector);check('update_request',0)
        ends.append(now)
    p['duration']=max(ends)/50
    p['events'].sort(key=lambda e:e['at']);p['checks'].sort(key=lambda c:c['at'])
    validate(p)
    return dict(procedure=p,cases=cases,source_verification=sources,loaded_words=loaded_words,
                full_navigation_initialization_validated=False)


def values(observation,computer):
    state=observation['computers'][computer]['state']
    nav=state['pgns_initialization']
    words=dict(clock=nav['clock_words'],tephem=nav['tephem_words'],
               LM_epoch=nav['lm_state_vector'][12:],CSM_epoch=nav['csm_state_vector'][12:])
    return {k:sum(signed(w)*(1<<14)**(len(v)-1-i) for i,w in enumerate(v)) for k,v in words.items()}


def assess(report,bundle):
    observations={tick(o['at']):o for o in report.get('observations',[])}
    checks=[];displays=[];quarantine=[]
    from original_runtime import decode_dsky
    for case in bundle['cases']:
        name=case['computer']
        before=observations[tick(case['before'])];after=observations[tick(case['after'])]
        expected=values(before,name);actual=values(after,name)
        first=before['computers'][name]['state'];last=after['computers'][name]['state']
        elapsed=Fraction((last['cycles']-first['cycles'])*1200,1024000)
        correction=case['delta'] if case['commit'] else 0
        expected['clock']+=float(elapsed)+(-correction if case['liftoff'] else correction)
        if case['liftoff']:
            expected['tephem']+=correction
            expected['LM_epoch']-=correction;expected['CSM_epoch']-=correction
        for field,value in expected.items():
            error=abs(actual[field]-value);tolerance=1 if field=='clock' else 0
            checks.append(dict(**case,quantity=field,expected=value,actual=actual[field],
                               error_centiseconds=error,tolerance_centiseconds=tolerance,passed=error<=tolerance))
        display=decode_dsky(last['relays'])
        displays.append(dict(computer=name,at=case['after'],display=display,passed=display['program']=='00'))
    initial=observations[100]
    for computer,entry in bundle['source_verification']['navigation_parameters']['computers'].items():
        for block in entry['blocks']:
            if block['loadable']:continue
            field=FIELDS[block['name']]
            original=initial['computers'][computer]['state']['pgns_initialization'][field]
            unchanged=all(o['computers'][computer]['state']['pgns_initialization'][field]==original
                          for o in observations.values())
            quarantine.append(dict(computer=computer,block=block['name'],passed=unchanged))
    passed=bool(report.get('passed')) and len(checks)==48 and all(c['passed'] for c in checks+displays+quarantine)
    return dict(passed=passed,clock_checks=checks,program_returns=displays,quarantined_blocks=quarantine,
                loaded_words=bundle['loaded_words'],full_navigation_initialization_validated=False)


def compare(native,cfs):
    if not native.get('passed') or not cfs.get('passed'):
        raise ValueError('Both acceptance runs must pass before comparison')
    if native['procedure_sha256']!=cfs['procedure_sha256']:
        raise ValueError('Different acceptance procedures')
    left={tick(o['at']):o for o in native['observations']}
    right={tick(o['at']):o for o in cfs['observations']}
    if set(left)!=set(right):raise ValueError('Missing or extra comparison checkpoints')
    count=0
    for at in left:
        for name in ('LM','CM'):
            a=left[at]['computers'][name]['state'];b=right[at]['computers'][name]['state']
            for field in ('pgns_initialization','cycles','relays'):
                if a[field]!=b[field]:raise ValueError(f'Native/cFS mismatch at {at/50}s: {name} {field}')
            count+=1
    return dict(passed=True,computer_checkpoints=count,fields=['pgns_initialization','cycles','relays'])


def rejected_inputs(bridge_factory=None):
    """Exercise cFS hardware-input range rejection while all computers stay paused."""
    if bridge_factory is None:
        from cfs_vehicle import Bridge
        bridge_factory=Bridge
    bridge=bridge_factory();results=[]
    try:
        bridge.wait(lambda:len(bridge.states)==4)
        if any(not s['paused'] for s in bridge.states.values()):raise ValueError('Paused cFS required')
        for computer,address,value in (('LM',0o15,0o100000),('CM',0o15,0o100000),
                                       ('LM',512,1),('CM',512,1)):
            before=copy.deepcopy(bridge.states[computer]);raised=False
            try:bridge.command(computer,'input',address,value)
            except ValueError:raised=True
            after=bridge.states[computer]
            passed=(raised and after['rejected_commands']==before['rejected_commands']+1 and
                    after['command_count']==before['command_count']+1 and
                    after['state']==before['state'] and after['cycles']==before['cycles'] and
                    after['paused']==1 and after['fault']==0)
            results.append(dict(computer=computer,address=address,value=value,passed=passed))
            if not passed:raise ValueError('cFS rejection changed engine state or lacked confirmation')
        return dict(passed=True,cases=results,all_computers_paused=all(s['paused'] for s in bridge.states.values()))
    finally:bridge.close()


def execute(native=False):
    bundle=build()
    if native:
        from navigation_initialization import run_native
        report=run_native(bundle,capture_checkpoints=True)
    else:
        from cfs_procedure import run
        report=run(bundle['procedure'],capture_checkpoints=True)
    report['procedure_sha256']=hashlib.sha256(json.dumps(bundle['procedure'],sort_keys=True).encode()).hexdigest()
    if report['passed']:
        report['acceptance']=assess(report,bundle)
        report['passed']=report['acceptance']['passed']
    if report['passed'] and not native:
        report['input_rejection']=rejected_inputs()
        report['passed'] &= report['input_rejection']['passed']
    report.update(backend='native original engines' if native else 'original-engine cFS',
                  source_verification=bundle['source_verification'],full_navigation_initialization_validated=False)
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--native',action='store_true')
    p.add_argument('--compare',type=Path);p.add_argument('--output',required=True,type=Path)
    a=p.parse_args()
    try:
        result=execute(a.native)
        if a.compare and result['passed']:
            result['native_comparison']=compare(json.loads(a.compare.read_text()),result)
    except Exception as exc:result=dict(passed=False,error=str(exc),full_navigation_initialization_validated=False)
    a.output.write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    print('PASS' if result['passed'] else 'FAIL: '+result.get('error','acceptance check failed'))
    raise SystemExit(0 if result['passed'] else 1)
