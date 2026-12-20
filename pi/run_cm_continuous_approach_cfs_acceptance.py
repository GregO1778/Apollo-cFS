"""Native/cFS replay of continuous CM approach and active Luminary physical docking."""
import argparse,json
from pathlib import Path
from cm_cfs_lm_preparation import PreparedCm
from run_cm_rendezvous_cfs_acceptance import CPU_FIELDS,register_word
from run_lm_reference_clock_cfs_acceptance import run as isolated
from run_cm_rendezvous_cfs_acceptance import compare_runs as compare_prefix
from cm_rendezvous_acceptance import run
from cm_continuous_approach import continuation
from cm_continuous_approach_evidence import assess


def compare_runs(native,actual):
    comparisons=compare_prefix(native,actual)
    left=native.get('continuation') or {};right=actual.get('continuation') or {}
    comparisons['continuous_approach']=bool(left) and {k:v for k,v in left.items() if k!='records'}=={k:v for k,v in right.items() if k!='records'}
    for key in ('passed','checks','start','end','target','joint','rows','error','active_lm','historical_validation'):
        comparisons['continuation.'+key]=key in left and key in right and left[key]==right[key]
    for key in ('departure','midcourse','arrival_braking','target_handoff','hard_dock_settling'):
        comparisons['records.'+key]=left.get('records',{}).get(key)==right.get('records',{}).get(key) and key in left.get('records',{})
    for record in ('lm_initialization','active_lm'):
        l=left.get('records',{}).get(record,{}).get('state',{});r=right.get('records',{}).get(record,{}).get('state',{})
        for key in CPU_FIELDS:
            valid=key in l and key in r
            if valid and key in ('pc','a','l','q','eb','fb'):valid=register_word(l[key])==register_word(r[key])
            elif valid:valid=l[key]==r[key]
            comparisons[record+'.'+key]=valid
    l=left.get('records',{}).get('active_lm',{}).get('link',{});r=right.get('records',{}).get('active_lm',{}).get('link',{})
    for key in ('boundaries','fault','phase','output_sha256','cm_cycles','lm_cycles'):
        comparisons['link.'+key]=key in l and key in r and l[key]==r[key]
    comparisons['cfs_active_lm']=right.get('active_lm') is True and r.get('backend')=='cfs' and r.get('ags_feedback_connected') is True
    return comparisons


def acceptance(lm,evidence_dir=None):
    native=run(terminal_braking=True,braking_mode='sps',continuation=lambda *a:continuation(*a,active_lm=True),progress=lambda row:print('native',json.dumps(row),flush=True))
    if evidence_dir is not None:(Path(evidence_dir)/"native.json").write_text(json.dumps(native,indent=2)+"\n")
    native_audit=assess(native)
    if not native['passed'] or not native_audit['passed']:return dict(passed=False,native=native,audits=dict(native=native_audit))
    actual=run(PreparedCm(lm.bridge),terminal_braking=True,braking_mode='sps',continuation=lambda *a:continuation(*a,active_lm=True),progress=lambda row:print('cFS',json.dumps(row),flush=True))
    if evidence_dir is not None:(Path(evidence_dir)/"cfs.json").write_text(json.dumps(actual,indent=2)+"\n")
    from cm_approach_parity import compare_runs as compare_flight
    comparisons=compare_flight(native,actual);audits=dict(native=native_audit,cfs=assess(actual))
    return dict(passed=actual['passed'] and all(comparisons.values()) and all(x['passed'] for x in audits.values()),native_cfs_match=all(comparisons.values()),comparisons=comparisons,audits=audits,native=native,cfs=actual,active_lm=True,historical_flight_validated=False)

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--runtime',required=True);parser.add_argument('--build',required=True);parser.add_argument('--output',required=True);args=parser.parse_args()
    result=isolated(args.runtime,args.output,lambda lm:acceptance(lm,args.output),'cm_continuous_approach',args.build,prepare=False)
    print(json.dumps(dict(passed=result['passed'],error=result.get('error'))));raise SystemExit(not result['passed'])
