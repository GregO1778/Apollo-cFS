"""Original-engine native/cFS comparison of deterministic LM staging faults."""
import argparse,copy,json
from pathlib import Path
from run_lm_staging_cfs_acceptance import run

def assess(runtime,build,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    base=json.loads(Path('scenarios/lm-timed-staging-bench.json').read_text())
    cases=[('healthy',(),(),.03,True),('backup_cut',('cable_cut',),(),.04,True),
           ('both_cuts_failed',('cable_cut',),('cable_cut',),None,True),
           ('both_structural_failed',('structural_release',),('structural_release',),None,True),
           ('both_deadface_failed',('deadface',),('deadface',),.03,False)]
    results={}
    for name,a,b,release,deadface in cases:
        config=copy.deepcopy(base)
        for channel,failed in (('A',a),('B',b)):
            config['staging_sequence']['channels'][channel]['failures']={k:k in failed for k in ('structural_release','deadface','cable_cut')}
        config['staging_sequence']['provenance']+='; deterministic grouped-actuator failure injection, not cartridge physics'
        results[name]=run(runtime,build,output/name,config,release,deadface)
    result=dict(passed=all(r['passed'] for r in results.values()),cases=results,full_category_c3_complete=False,physical_calibration_verified=False)
    (output/'summary.json').write_text(json.dumps(result,indent=2)+'\n');return result

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('runtime','build','output'):p.add_argument('--'+k,required=True)
    a=p.parse_args();r=assess(a.runtime,a.build,a.output);print(json.dumps(dict(passed=r['passed'])));raise SystemExit(not r['passed'])
