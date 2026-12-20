"""Original P27 V70/V73 clock updates with correlated read-only verification.

References: pinned Luminary210/Artemis072 UPDATE_PROGRAM.agc, V70 and V73.
Offsets are caller-supplied integer centiseconds, not inferred Apollo 17 epochs.
No TIME registers, erasable cells, flags or program counters are written by host.
"""
from fractions import Fraction
import hashlib
from pathlib import Path
from agc_initialization_profiles import profile
from agc_state_units import encode
ROOT=Path(__file__).resolve().parent


def clock_keys(centiseconds, liftoff=False, commit=True):
    if type(centiseconds) is not int or abs(centiseconds) >= 1 << 28:
        raise ValueError('Clock correction must be integer centiseconds in DP range')
    if type(liftoff) is not bool or type(commit) is not bool:
        raise ValueError('Boolean liftoff and commit controls required')
    words=encode(centiseconds,1<<28)
    text=('V70E' if liftoff else 'V73E')+''.join(format(w,'05o')+'E' for w in words)
    text+='V33E' if commit else 'V34E'
    return [{'V':'VERB','E':'ENTER'}.get(c,c) for c in text]


def signed(word):
    return -(word ^ 0o77777) if word & 0o40000 else word


def read_snapshot(session):
    p=profile(session.program)
    def read(address,count):
        return [session.command({'command':'memory','bank':a//0o400,'address':a%0o400})['value']
                for a in range(address,address+count)]
    state=session.command({'command':'state'})
    raw={'clock':read(0o24,2),'tephem':read(0o1706,3),
         'LM_epoch':read(p['LM']+12,2),'CSM_epoch':read(p['CSM']+12,2)}
    values={name:sum(signed(w)*(1<<14)**(len(words)-1-i) for i,w in enumerate(words))
            for name,words in raw.items()}
    return dict(cycles=state['cycles'],display=state['dsky'],words=raw,centiseconds=values)


def apply_clock_increment(session,centiseconds,liftoff=False,commit=True):
    keys=clock_keys(centiseconds,liftoff,commit)
    before=read_snapshot(session)
    if before['display']['program']!='00':
        raise ValueError('Clock update requires original AGC P00')
    for key in keys:session.command({'command':'key','key':key})
    session.command({'command':'step','seconds':1})
    after=read_snapshot(session)
    elapsed=Fraction((after['cycles']-before['cycles'])*1200,1024000)
    correction=centiseconds if commit else 0
    clock_delta=-correction if liftoff else correction
    expected=dict(before['centiseconds'])
    expected['clock']+=float(elapsed)+clock_delta
    if liftoff:
        expected['tephem']+=correction
        expected['LM_epoch']-=correction
        expected['CSM_epoch']-=correction
    checks=[]
    for name,value in expected.items():
        error=abs(after['centiseconds'][name]-value)
        # CPU slice boundaries need not coincide with the 10 ms hardware tick.
        tolerance=1.0 if name=='clock' else 0
        checks.append(dict(quantity=name,expected=value,actual=after['centiseconds'][name],
                           error_centiseconds=error,tolerance_centiseconds=tolerance,
                           passed=error<=tolerance))
    passed=all(c['passed'] for c in checks) and after['display']['program']=='00'
    result=dict(passed=passed,verb=70 if liftoff else 73,committed=commit,
                requested_centiseconds=centiseconds,elapsed_centiseconds=float(elapsed),
                checks=checks,before=before,after=after,
                source_sha256=hashlib.sha256((ROOT/'original/programs'/session.program/'UPDATE_PROGRAM.agc').read_bytes()).hexdigest(),
                historical_clock_zero_verified=False)
    if not passed:raise ValueError('Original clock-update verification failed: '+str(result))
    return result


def native_acceptance(program):
    from original_runtime import OriginalSession
    from agc_p27 import apply_block,apply_physical_state
    from apollo17_navigation_load import verify
    session=OriginalSession()
    try:
        session.command({'command':'load','program':program})
        session.command({'command':'step','seconds':2})
        for key in ('RSET','VERB','3','7','ENTER','0','0','ENTER'):
            session.command({'command':'key','key':key})
        load=next(v for v in verify()['loads'].values() if v['program']==program)
        apply_block(session,load['tephem_address'],load['tephem_words'])
        for vehicle in ('LM','CSM'):
            apply_physical_state(session,vehicle,[1800000,0,0],[0,1500,0],600,'moon')
        results=[]
        for liftoff,delta,commit in [(False,12345,False),(False,12345,True),
                                     (False,-2345,True),(True,123,False),
                                     (True,123,True),(True,-123,True)]:
            results.append(apply_clock_increment(session,delta,liftoff,commit))
        return dict(passed=all(r['passed'] for r in results),program=program,results=results,
                    image_identity=session.identity(),synthetic_epochs=True,
                    full_navigation_initialization_validated=False)
    finally:session.close()


if __name__=='__main__':
    import argparse,json
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    computers={p:native_acceptance(p) for p in ('Luminary210','Artemis072')}
    report=dict(passed=all(r['passed'] for r in computers.values()),computers=computers,
                backend='native original engines',full_navigation_initialization_validated=False)
    args.output.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
    print('PASS' if report['passed'] else 'FAIL')
    raise SystemExit(0 if report['passed'] else 1)
