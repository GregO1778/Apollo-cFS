"""Independent analytic release times and original native/cFS staging supply faults."""
import argparse,copy,json,math
from pathlib import Path
from run_lm_staging_cfs_acceptance import run

def assess(runtime,build,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    base=json.loads(Path('scenarios/lm-timed-staging-bench.json').read_text())
    base['staging_sequence']['power_response']=dict(threshold=.5,discharge_tau_s=.01,provenance='Engineering normalized RC estimate: half-supply threshold, 10 ms discharge, retained K3/sequence; not flight circuit calibration')
    def event(t,c,on):return dict(seconds=t,channel=c,powered=on)
    loss=[event(.02,c,False) for c in ('A','B')]
    # Separate analytic solution: A has charged K4 for 5 ms at power loss,
    # then discharges for 20 ms before recovery. No plant timer is consulted.
    q=(1-math.exp(-.005*math.log(2)/.015))*math.exp(-.020/.010)
    recovery=.04+.015/math.log(2)*math.log((1-q)/.5)
    cases=[('nominal',[],.03),('primary_lost',[event(.02,'A',False)],.04),
           ('both_lost',loss,None),('primary_restored',loss+[event(.04,'A',True)],recovery),
           ('start_interrupted',[event(0.,c,False) for c in ('A','B')]+[event(.02,'A',True)],.05)]
    results={name:run(runtime,build,output/name,copy.deepcopy(base),release,True,events) for name,events,release in cases}
    result=dict(passed=all(r['passed'] for r in results.values()),cases=results,
        analytic_recovery_seconds=recovery,full_category_c3_complete=False,physical_calibration_verified=False,
        scope='Estimated normalized RC staging response with original native/cFS sensor and dynamics equality')
    (output/'summary.json').write_text(json.dumps(result,indent=2)+'\n');return result

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('runtime','build','output'):p.add_argument('--'+key,required=True)
    a=p.parse_args();r=assess(a.runtime,a.build,a.output);print(json.dumps(dict(passed=r['passed'])));raise SystemExit(not r['passed'])
