"""Verify complete Saturn runtime parity and injection from the three run files."""
import argparse,hashlib,json,math
from pathlib import Path
from saturn_injection_validation import assess as injection

FIELDS=('liftoff_input','frames','events','feedback','inputs','samples','plant','navigation','trajectory_samples')
REQUIRED=FIELDS+('original_state','acknowledged','healthy')

def assess(native,cfs,summary):
    checks={};issues=[]
    try:
        checks['summary_passed']=summary.get('passed') is True and summary.get('sources_unchanged') is True
        checks['all_required_comparisons']=all(summary['checks'].get(k) is True for k in REQUIRED)
        checks['records_recompared']=all(k in native and k in cfs and native[k]==cfs[k] for k in FIELDS)
        checks['same_configuration']=all(k in native and native[k]==cfs.get(k) for k in ('configuration','navigation_configuration'))
        checks['full_13400_second_records']=all(type(r['plant']['seconds']) in (int,float) and math.isfinite(r['plant']['seconds']) and r['plant']['seconds']>=13400 for r in (native,cfs))
        checks['complete_navigation_boundaries']=type(summary['navigation_boundaries']) is int and summary['navigation_boundaries']>=670000
        d=summary['diagnostics'];checks['confirmed_without_failure']=type(d['commands_sent']) is int and d['commands_sent']>0 and d['commands_sent']==d['commands_confirmed'] and not d['recent_failures'] and d['automatic_retries'] is False
        checks['native_injection']=injection(native)['passed'];cfs_checks=injection(cfs)['checks']
        # Older cFS records keep executable identities in the sibling summary,
        # not in the plant record. Validate that explicit source separately.
        identities=summary.get('source_identity',{})
        checks['cfs_source_identity_from_summary']=bool(identities) and all(isinstance(v,str) and len(v)==64 and all(c in '0123456789abcdef' for c in v) for v in identities.values())
        checks['cfs_injection']=all(v for k,v in cfs_checks.items() if k!='source_identity_present')
    except (KeyError,TypeError,ValueError) as error:
        checks['complete_evidence']=False;issues.append(str(error))
    passed=bool(checks) and all(checks.values()) and not issues
    return dict(passed=passed,checks=checks,issues=issues,full_duration_runtime_parity_complete=passed,original_controlled_injection_execution_complete=passed,physical_calibration_verified=False,historical_trajectory_validated=False,full_category_c_complete=False)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('native','cfs','summary','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();paths={k:getattr(a,k) for k in ('native','cfs','summary')};raw={k:v.read_bytes() for k,v in paths.items()}
    result=assess(**{k:json.loads(v) for k,v in raw.items()});result['input_sha256']={k:hashlib.sha256(v).hexdigest() for k,v in raw.items()}
    a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result));raise SystemExit(not result['passed'])
