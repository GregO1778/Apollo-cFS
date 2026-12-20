"""Compare matching-clock native/cFS flights; this is backend parity, not flight calibration."""
import argparse,hashlib,json,math
from pathlib import Path
CLOCK='Exact integer 20 ms barriers with ceiling AGC cycles, matching cFS'

def compare(native,cfs):
    if not native.get('acceptance',{}).get('passed') or not cfs.get('acceptance',{}).get('passed'):
        raise ValueError('Both powered-flight acceptances must pass first')
    if native.get('clock_policy')!=CLOCK or native.get('source_unchanged_during_run') is not True:
        raise ValueError('Verified matching native clock and source identity required')
    if cfs.get('backend')!='Original Luminary in NASA cFS; acknowledged software-bus I/O':
        raise ValueError('Actual original cFS record required')
    if native['vehicle']['configuration']!=cfs['vehicle']['configuration']:
        raise ValueError('Identical physical configurations required')
    a,b=native['trace'],cfs['trace']
    if len(a)!=len(b) or len(a)<2:raise ValueError('Equal complete trace lengths required; no truncation or interpolation')
    peak=dict(seconds=0.,position_m=0.,velocity_m_s=0.)
    rotation=all('attitude' in r and 'rate' in r for trace in (a,b) for r in trace)
    if any('attitude' in r or 'rate' in r for trace in (a,b) for r in trace) and not rotation:
        raise ValueError('Complete attitude and rate histories required when recorded')
    if rotation:peak.update(attitude_rad=0.,rate_rad_s=0.)
    exact=('fuel_kg','engine_force_n','nav_position','nav_velocity','dsky','program')
    mismatches={k:0 for k in exact if k in a[0] or k in b[0]}
    last=[-math.inf,-math.inf]
    for x,y in zip(a,b):
        for i,row in enumerate((x,y)):
            if not math.isfinite(row['seconds']) or row['seconds']<=last[i]:raise ValueError('Strictly ordered finite trace times required')
            last[i]=row['seconds']
            for key in ('position','velocity'):
                if len(row[key])!=3 or not all(type(v) in (int,float) and math.isfinite(v) for v in row[key]):raise ValueError('Finite physical state vectors required')
        peak['seconds']=max(peak['seconds'],abs(x['seconds']-y['seconds']))
        peak['position_m']=max(peak['position_m'],math.dist(x['position'],y['position']))
        peak['velocity_m_s']=max(peak['velocity_m_s'],math.dist(x['velocity'],y['velocity']))
        if rotation:
            for row in (x,y):
                for key,n in (('attitude',4),('rate',3)):
                    if len(row[key])!=n or not all(type(v) in (int,float) and math.isfinite(v) for v in row[key]):
                        raise ValueError('Finite attitude and angular rate required')
                if abs(math.hypot(*row['attitude'])-1)>1e-8:raise ValueError('Unit attitude quaternion required')
            # q and -q encode the same rotation; atan2 retains small-angle precision.
            minus=math.dist(x['attitude'],y['attitude'])
            plus=math.hypot(*(u+v for u,v in zip(x['attitude'],y['attitude'])))
            peak['attitude_rad']=max(peak['attitude_rad'],4*math.atan2(min(minus,plus),max(minus,plus)))
            peak['rate_rad_s']=max(peak['rate_rad_s'],math.dist(x['rate'],y['rate']))
        for key in mismatches:mismatches[key]+=key not in x or key not in y or x.get(key)!=y.get(key)
    limits=dict(seconds=1e-9,position_m=.01,velocity_m_s=.0001)
    if rotation:limits.update(attitude_rad=1e-6,rate_rad_s=1e-7)
    states=cfs['final_cfs_computers'];diagnostics=cfs['bridge_diagnostics']
    synchronized=set(states)=={'LM','CM','AGS','LVDC'} and len({s['step_sequence'] for s in states.values()})==1 and all(s['paused']==1 and s['fault']==0 for s in states.values())
    acknowledged=diagnostics['commands_sent']==diagnostics['commands_confirmed'] and not diagnostics['recent_failures'] and diagnostics['automatic_retries'] is False
    final_computer=(native['computer']['cycles']==cfs['computer']['cycles'] and native['computer']['dsky']==cfs['computer']['dsky'])
    return dict(passed=all(peak[k]<=limits[k] for k in peak) and not any(mismatches.values()) and synchronized and acknowledged and final_computer,
        samples=len(a),maximum_differences=peak,limits=limits,exact_sample_mismatches=mismatches,
        synchronized_cfs=synchronized,all_commands_confirmed=acknowledged,final_computer_matches=final_computer,
        scope='Same physical model and clock policy on native Windows and original Linux cFS; numerical backend agreement only',
        independent_physical_validation=False,historical_flight_validated=False)

def main():
    p=argparse.ArgumentParser();p.add_argument('native',type=Path);p.add_argument('cfs',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    result=compare(json.loads(a.native.read_text()),json.loads(a.cfs.read_text()))
    result['inputs']=[dict(path=str(x.resolve()),sha256=hashlib.sha256(x.read_bytes()).hexdigest()) for x in (a.native,a.cfs)]
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2));return 0 if result['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
