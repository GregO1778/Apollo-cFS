"""Assess a preserved complete native/cFS flight against frozen build identities.

Reassessment changes no simulation inputs, physical models, or flight limits.
The original runtime report remains immutable, including earlier comparison
failures caused by different native/cFS CPU snapshot representations.
"""
import argparse,hashlib,json
from pathlib import Path
from cm_approach_parity import compare_runs
from cm_continuous_approach_evidence import assess
from cfs_vehicle import check_barrier


def assess_runtime(report,manifest):
    checks={};comparisons={};audits={};error=None
    try:
        flight=report['cm_continuous_approach']
        native=flight['native'];actual=flight['cfs']
        audits={'native':assess(native),'cfs':assess(actual)}
        comparisons=compare_runs(native,actual)
        checks['no_runtime_exception']=not report.get('error')
        checks['flight_checks']=native['passed'] is True and actual['passed'] is True
        checks['independent_audits']=all(a['passed'] for a in audits.values())
        checks['native_cfs_parity']=bool(comparisons) and all(comparisons.values())
        diagnostics=report['diagnostics']
        checks['confirmed_commands']=diagnostics['commands_sent']>0 and diagnostics['commands_sent']==diagnostics['commands_confirmed'] and not diagnostics['recent_failures']
        checks['runtime_unchanged']=report['runtime_unchanged'] is True
        checks['build_modules_unchanged']=report['build_modules_unchanged'] is True
        states=report['final_computers'];sequence=states['CM']['step_sequence']
        check_barrier(states,sequence)
        checks['final_barrier']=sequence>0 and states['CM']['cycles']==actual['state']['cycles'] and states['LM']['cycles']==actual['continuation']['records']['active_lm']['state']['cycles']
        isolation=report['isolation']
        checks['private_runtime']=isolation['ipc_namespace']!=isolation['host_ipc_namespace'] and isolation['user_namespace']!=isolation['host_user_namespace']
        checks['recorded_sources_match_frozen_build']=all(r['source_sha256'] and all(manifest.get(k)==v for k,v in r['source_sha256'].items()) for r in (native,actual))
        modules=report['tested_module_sha256']
        checks['compiled_modules_match_frozen_build']=set(Path(k).name for k in modules)=={'orig_lm.so','orig_cm.so','orig_ags.so','orig_lvdc.so','orig_io.so'} and all(manifest.get('install/cpu1/cf/'+Path(k).name)==v for k,v in modules.items())
        identities=report['runtime_identity']
        checks['runtime_files_match_frozen_build']=bool(identities) and all(manifest.get('install/cpu1/cf/'+k)==v for k,v in identities.items())
    except (KeyError,TypeError,ValueError,IndexError,ArithmeticError) as exc:
        error=type(exc).__name__+': '+str(exc)
    return dict(passed=error is None and bool(checks) and all(checks.values()),checks=checks,comparisons=comparisons,audits=audits,error=error,
                scope='Continuous synthetic-orbit CM approach and active Luminary docking on cFS',historical_flight_validated=False)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('input',type=Path);p.add_argument('--manifest',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();raw=args.input.read_bytes();manifest=args.manifest.read_bytes()
    result=assess_runtime(json.loads(raw),json.loads(manifest))
    result.update(input_sha256=hashlib.sha256(raw).hexdigest(),manifest_sha256=hashlib.sha256(manifest).hexdigest(),assessment_source_sha256={name:hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest() for name in ('assess_cm_cfs_approach.py','cm_approach_parity.py','cm_continuous_approach_evidence.py','run_cm_continuous_approach_cfs_acceptance.py')})
    with args.output.open('x',encoding='utf-8') as stream:json.dump(result,stream,indent=2,allow_nan=False)
    print(json.dumps(dict(passed=result['passed'],failed_checks=[k for k,v in result['checks'].items() if not v],failed_comparisons=[k for k,v in result['comparisons'].items() if not v],error=result['error'])))
    return 0 if result['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
