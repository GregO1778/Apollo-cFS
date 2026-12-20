"""Negative acceptance tests against a preserved complete cFS approach run."""
import argparse,copy,json
from pathlib import Path
from assess_cm_cfs_approach import assess_runtime


def check(report,manifest):
    results={'unmodified_evidence_passes':assess_runtime(report,manifest)['passed']}
    def cfs(r):return r['cm_continuous_approach']['cfs']
    def continuation(r):return cfs(r)['continuation']
    changes={
        'runtime_exception':lambda r:r.update(error='injected runtime failure'),
        'unconfirmed_command':lambda r:r['diagnostics'].__setitem__('commands_confirmed',0),
        'transport_failure':lambda r:r['diagnostics']['recent_failures'].append({'error':'injected'}),
        'runtime_modified':lambda r:r.__setitem__('runtime_unchanged',False),
        'module_modified':lambda r:r.__setitem__('build_modules_unchanged',False),
        'lost_cpu_barrier':lambda r:r['final_computers']['AGS'].__setitem__('step_sequence',0),
        'host_ipc':lambda r:r['isolation'].__setitem__('ipc_namespace',r['isolation']['host_ipc_namespace']),
        'changed_source':lambda r:cfs(r)['source_sha256'].__setitem__('cm_active_lm_handoff.py','0'*64),
        'changed_module':lambda r:r['tested_module_sha256'].__setitem__(next(iter(r['tested_module_sha256'])),'0'*64),
        'changed_control':lambda r:cfs(r)['state'].__setitem__('channel14',-1),
        'changed_sensor':lambda r:cfs(r)['state']['sensors']['cdu'].__setitem__(0,-1),
        'changed_trajectory':lambda r:continuation(r)['end']['velocity_m_s'].__setitem__(0,0.),
        'missing_latch':lambda r:continuation(r)['joint']['ring_latches'].__setitem__(0,False),
        'missing_settling':lambda r:continuation(r)['records']['hard_dock_settling'].__setitem__('end_seconds',0.),
        'lost_output_history':lambda r:continuation(r)['records']['active_lm']['link']['output_sha256'].__setitem__('LM','0'*64),
        'disconnected_feedback':lambda r:continuation(r)['records']['active_lm']['link'].__setitem__('ags_feedback_connected',False),
        'native_backend':lambda r:continuation(r)['records']['active_lm']['link'].__setitem__('backend','native'),
        'missing_flight':lambda r:r.pop('cm_continuous_approach'),
    }
    for name,change in changes.items():
        altered=copy.deepcopy(report);change(altered)
        results['reject_'+name]=not assess_runtime(altered,manifest)['passed']
    altered=dict(manifest);altered['cm_active_lm_handoff.py']='0'*64
    results['reject_wrong_manifest']=not assess_runtime(report,altered)['passed']
    return dict(passed=all(results.values()),checks=results)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('input',type=Path);p.add_argument('--manifest',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    result=check(json.loads(a.input.read_text()),json.loads(a.manifest.read_text()))
    with a.output.open('x') as f:json.dump(result,f,indent=2)
    print(json.dumps(result));raise SystemExit(not result['passed'])
