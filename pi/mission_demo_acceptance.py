"""Compare educational C mission physics at identical native/cFS boundaries."""
import argparse,json,time,math
from pathlib import Path
from flight import Flight

CASES=[(n,None) for n in range(1,8)]+[(1,(0,0)),(4,(1,0)),(6,(3,1))]
def wait(client,predicate):
    end=time.monotonic()+8
    while time.monotonic()<end:
        s=client.snapshot()
        if predicate(s):return s
        time.sleep(.02)
    raise RuntimeError('cFS command result not observed before timeout')

def compare(a,b,path='state'):
    if isinstance(a,dict):
        for key,value in a.items():compare(value,b[key],path+'.'+key)
    elif isinstance(a,list):
        assert len(a)==len(b),path
        for i,value in enumerate(a):compare(value,b[i],path+f'[{i}]')
    elif isinstance(a,(float,int)):
        assert math.isclose(a,b,rel_tol=2e-10,abs_tol=2e-6),(path,a,b)
    else:assert a==b,(path,a,b)

def run(cfs=False):
    client=None;results=[];boundaries=0
    if cfs:
        from cfs_backend import CfsFlight
        client=CfsFlight();client.command('pause');wait(client,lambda s:s['paused']==1)
    try:
        for scenario,fault in CASES:
            f=Flight();f.command('mission',scenario)
            if client:
                client.command('mission',scenario);wait(client,lambda s:s['demo']['scenario']==scenario and s['time']==0 and s['paused']==1)
            if fault:
                f.command('demo_fault',*fault)
                if client:
                    client.command('demo_fault',*fault)
                    key={0:'thrust_scale',1:'autopilot',3:'chute_failed'}[fault[0]]
                    wait(client,lambda s:s['demo'][key]==fault[1])
            samples=[]
            for _ in range(41):
                f.tick(6000);expected=f.snapshot()
                if client:
                    client.command('demo_step',60)
                    actual=wait(client,lambda s:abs(s['time']-expected['time'])<.001)
                    for key in ('time','demo','mass','fuel','throttle','engine','contact','crashed','event'):
                        compare(expected[key],actual[key],key)
                    assert actual['paused']==1
                samples.append(dict(time=expected['time'],demo=expected['demo'],mass=expected['mass'],fuel=expected['fuel']))
                boundaries+=1
                if expected['demo']['done']:break
            assert expected['demo']['done'] and bool(expected['demo']['failed'])==bool(fault),(scenario,fault,expected)
            results.append(dict(scenario=scenario,fault=fault,samples=samples,passed=True))
        return dict(passed=True,backend='cFS compared with native' if cfs else 'native',matched_boundaries=boundaries if cfs else 0,cases=results,original_flight_software_control=False,historical_mission_validated=False)
    finally:
        if client:client.command('pause');client.close()

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--cfs',action='store_true');p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    report=run(a.cfs);a.output.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8');print('Passed',len(report['cases']),'cases;',report['matched_boundaries'],'matched boundaries')
